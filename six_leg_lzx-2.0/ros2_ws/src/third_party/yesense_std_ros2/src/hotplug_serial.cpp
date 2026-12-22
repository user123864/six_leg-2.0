// hotplug_serial.cpp
#include "hotplug_serial.h"
#include "thread_affinity.h"
#include <boost/asio.hpp>
#include <atomic>
#include <functional>
#include <thread>
#include <vector>
#include <chrono>
#include <mutex>
#include <iostream>
#include <termios.h>  // tcflush

namespace yesense
{

HotplugSerial::HotplugSerial(std::string device,
                             unsigned baudrate,
                             std::chrono::milliseconds retry0,
                             std::chrono::milliseconds retryMax)
    : device_(std::move(device)),
      baud_(baudrate),
      io_(),
      serial_(io_),
      timer_(io_),
      retry0_(retry0),
      retryMax_(retryMax) {}

HotplugSerial::~HotplugSerial() { stop(); }

void HotplugSerial::set_callback(DataCb cb) { cb_ = std::move(cb); }

// 添加状态回调设置函数
void HotplugSerial::set_status_callback(StatusCb cb) { status_cb_ = std::move(cb); }

void HotplugSerial::set_thread_affinity(int cpu_id, int rt_priority)
{
    worker_cpu_ = cpu_id;
    worker_rt_priority_ = rt_priority;
}

void HotplugSerial::start()
{
    if (running_.exchange(true))
        return;
    worker_ = std::thread([this]
                          { open_and_run(); });
}

void HotplugSerial::stop()
{
    if (!running_.exchange(false))
        return;
    boost::system::error_code ec;
    boost::asio::post(io_, [this]
             {
      boost::system::error_code ec2;
      timer_.cancel(ec2);
      serial_.cancel(ec2);
      serial_.close(ec2); });
    if (worker_.joinable())
        worker_.join();
}

// 线程安全写
void HotplugSerial::write(const uint8_t *data, size_t n)
{
    if (!running_)
        return;
        
    std::lock_guard<std::mutex> lk(wmtx_);
    wbuf_.insert(wbuf_.end(), data, data + n);
    boost::asio::post(io_, [this]
             { do_write(); });
}

void HotplugSerial::open_and_run()
{
    apply_realtime_affinity(worker_cpu_, worker_rt_priority_, "hotplug_serial");

    schedule_open(std::chrono::milliseconds(0));
    io_.run();
}

void HotplugSerial::schedule_open(std::chrono::milliseconds delay)
{
#if BOOST_VERSION >= 106600
    // 新版本Boost使用std::chrono
    timer_.expires_after(delay);
#else
    // 旧版本Boost使用posix_time
    boost::posix_time::time_duration boost_delay =
        boost::posix_time::milliseconds(delay.count());
    timer_.expires_from_now(boost_delay);
#endif
    timer_.async_wait([this, delay](const boost::system::error_code &ec)
                      {
      if (ec || !running_) return;
      try_open(delay); });
}

void HotplugSerial::try_open(std::chrono::milliseconds lastDelay)
{
    std::cout << "[HotplugSerial] Trying to open port: " << device_ << std::endl;
    boost::system::error_code ec;
    serial_.open(device_, ec);
    if (ec)
    {
        // 设备未在：指数退避
        auto nd = std::min(lastDelay.count() ? lastDelay * 2 : retry0_, retryMax_);
        schedule_open(nd);

        // 通知状态变化：连接失败
        if (status_cb_)
        {
            status_cb_(false);
        }

        return;
    }
    
    // 配置串口
    serial_.set_option(boost::asio::serial_port_base::baud_rate(baud_));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));

    // 刷新串口缓冲区，丢弃打开/配置期间积累的陈旧数据
    // （与 v1.4 serial::Serial 的 flushInput()/flushOutput() 对齐）
    ::tcflush(serial_.native_handle(), TCIOFLUSH);

    // 串口成功打开，通知状态变化
    if (status_cb_)
    {
        status_cb_(true);
    }

    std::cout << "[HotplugSerial] Serial port: " << device_ << " initialized and opened." << std::endl;

    // 开始异步读
    do_read();
}

void HotplugSerial::do_read()
{
    serial_.async_read_some(boost::asio::buffer(rbuf_),
                            [this](const boost::system::error_code &ec, std::size_t n)
                            {
                                if (!running_)
                                    return;
                                if (!ec)
                                {
                                    if (cb_ && n)
                                        cb_(rbuf_.data(), n);
                                    do_read();
                                }
                                else
                                {
                                    // 拔掉/错误 -> 关闭并重连
                                    std::cout << "[HotplugSerial] Serial error detected, reconnecting..." << std::endl;
                                    boost::system::error_code ec2;
                                    serial_.cancel(ec2);
                                    serial_.close(ec2);

                                    // 通知状态变化：连接断开
                                    if (status_cb_)
                                    {
                                        status_cb_(false);
                                    }

                                    schedule_open(retry0_);
                                }
                            });
}

void HotplugSerial::do_write()
{
    if (writing_)
        return;
    std::lock_guard<std::mutex> lk(wmtx_);
    if (wbuf_.empty())
        return;
    writing_ = true;
    auto n = std::min(wbuf_.size(), static_cast<size_t>(4096));
    wtmp_.assign(wbuf_.begin(), wbuf_.begin() + n);
    wbuf_.erase(wbuf_.begin(), wbuf_.begin() + n);

    boost::asio::async_write(serial_, boost::asio::buffer(wtmp_),
                             [this](const boost::system::error_code &ec, std::size_t /*n*/)
                             {
                                 writing_ = false;
                                 if (!running_)
                                     return;
                                 if (ec)
                                 {
                                     boost::system::error_code ec2;
                                     serial_.cancel(ec2);
                                     serial_.close(ec2);
                                     schedule_open(retry0_);
                                     return;
                                 }
                                 // 继续写剩余
                                 std::lock_guard<std::mutex> lk2(wmtx_);
                                 if (!wbuf_.empty())
                                     boost::asio::post(io_, [this]
                                              { do_write(); });
                             });
}

} // namespace yesense

#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <boost/version.hpp>
#include <boost/asio.hpp>
#include <boost/asio/serial_port.hpp>

// 老版本兼容层
#if BOOST_VERSION >= 106600
#include <boost/asio/steady_timer.hpp>
using IoContext = boost::asio::io_context;
using SteadyTimer = boost::asio::steady_timer;
#define ASIO_TIMER_EXPIRES_AFTER(timer, ms) (timer).expires_after(std::chrono::milliseconds(ms))
#else
#include <boost/asio/deadline_timer.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
using IoContext = boost::asio::io_service;
using SteadyTimer = boost::asio::deadline_timer;
#define ASIO_TIMER_EXPIRES_AFTER(timer, ms) (timer).expires_from_now(boost::posix_time::milliseconds(ms))
#endif

namespace yesense
{

class HotplugSerial
{
public:
  using DataCb = std::function<void(const uint8_t *, size_t)>; // 数据回调函数
  using StatusCb = std::function<void(bool)>;                  // 状态回调

  HotplugSerial(std::string device,
                unsigned baudrate = 115200,
                std::chrono::milliseconds retry0 = std::chrono::milliseconds(200),
                std::chrono::milliseconds retryMax = std::chrono::seconds(5));

  ~HotplugSerial();

  void set_callback(DataCb cb);
  void set_status_callback(StatusCb cb);

  /**
   * 设置 io_context worker 线程的 CPU 亲和性 / 实时优先级。
   * 必须在 start() 之前调用。
   *   cpu_id < 0  表示不绑核（默认行为）。
   *   rt_priority <= 0 表示不修改调度策略（默认行为）。
   */
  void set_thread_affinity(int cpu_id, int rt_priority);

  void start();
  void stop();
  void write(const uint8_t *data, size_t n);
  bool is_open() const { return serial_.is_open(); }

private:
  void open_and_run();
  void schedule_open(std::chrono::milliseconds delay);
  void try_open(std::chrono::milliseconds lastDelay);
  void do_read();
  void do_write();

private:
  std::string device_;
  unsigned baud_{115200};

  IoContext io_;
  boost::asio::serial_port serial_{io_};
  SteadyTimer timer_{
#if BOOST_VERSION >= 106600
      io_
#else
      io_, boost::posix_time::milliseconds(0)
#endif
  };

  std::thread worker_;
  std::atomic<bool> running_{false};

  std::array<uint8_t, 4096> rbuf_{};
  DataCb cb_{};
  StatusCb status_cb_; // 状态回调

  std::mutex wmtx_;
  std::vector<uint8_t> wbuf_, wtmp_;
  std::atomic<bool> writing_{false};

  std::chrono::milliseconds retry0_;
  std::chrono::milliseconds retryMax_;

  // worker 线程绑核 / RT 优先级配置（默认 -1/0：不修改）
  int worker_cpu_{-1};
  int worker_rt_priority_{0};
};

} // namespace yesense

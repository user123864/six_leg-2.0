// Offline body-relative gait planning. No ROS, CAN, odometry or motor actions.
#include <hexapod_model/robot_model.hpp>
#include <hexapod_gait/tripod_gait.hpp>
#include <nlohmann/json.hpp>
#include <Eigen/SVD>
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <string>
using Json=nlohmann::json;
constexpr double pi=3.14159265358979323846;
int main(int argc,char **argv) {
  try {
    if(argc!=2) {throw std::invalid_argument("Expected URDF file");}
    Json request;std::cin>>request;
    auto model=hexapod_model::RobotModel::from_urdf_file(argv[1]);
    const auto start=request.at("stand_deg").get<std::vector<double>>();
    const auto signs=request.at("directions").get<std::vector<double>>();
    const auto zeros=request.at("zeros_rad").get<std::vector<double>>();
    const auto lower=request.at("lower_deg").get<std::vector<double>>();
    const auto upper=request.at("upper_deg").get<std::vector<double>>();
    if(start.size()!=18 || signs.size()!=18 || zeros.size()!=18 || lower.size()!=18 || upper.size()!=18) {
      throw std::invalid_argument("Expected 18 calibrated joints");
    }
    const double period=request.at("period_sec"),height=request.at("step_height_m");
    double speed=request.at("forward_m_s");
    std::string direction=request.value("direction",std::string("forward"));
    if(speed<0.) {
      if(request.contains("direction")) {throw std::invalid_argument("Use positive speed with an explicit direction");}
      direction="backward";speed=-speed;
    }
    double vx=0.,vy=0.;
    // Operator forward is model -X; operator left is model -Y.
    if(direction=="forward") {vx=-speed;}
    else if(direction=="backward") {vx=speed;}
    else if(direction=="left") {vy=-speed;}
    else if(direction=="right") {vy=speed;}
    else {throw std::invalid_argument("Expected forward, backward, left or right direction");}
    const int cycles=request.at("cycles");
    if(!std::isfinite(period)||period<2.||period>8.||!std::isfinite(speed)||speed<=0.||speed>.04||
       !std::isfinite(height)||height<.003||height>.025||cycles<1||cycles>8) {
      throw std::invalid_argument("Invalid commissioned wave gait settings");
    }
    hexapod_model::JointVector seed;
    hexapod_gait::FootPositions neutral;
    for(int i=0;i<18;++i) {
      if(!std::isfinite(start[i])||!std::isfinite(zeros[i])||std::abs(signs[i])!=1.) {throw std::invalid_argument("Invalid calibration");}
      seed[i]=(start[i]*pi/180.-zeros[i])/signs[i];
    }
    for(int leg=0;leg<6;++leg) {neutral[leg]=model.forward_kinematics(static_cast<hexapod_model::Leg>(leg),seed.segment<3>(3*leg));}
    hexapod_gait::Config config;config.frequency_hz=1./period;config.duty_factor=5./6.;
    config.phase_offsets={{0.,2./6.,4./6.,3./6.,5./6.,1./6.}};
    config.step_height=height;config.max_stride=.08;config.smoothing_time=.2;
    hexapod_gait::TripodGait gait(neutral,config);
    constexpr double dt=.01;
    const double drive_end=1.+cycles*period,duration=std::ceil((drive_end+7.)/dt)*dt;
    Json knots=Json::array();double max_error=0.,peak_velocity=0.;
    for(int k=0;k<=std::lround(duration/dt);++k) {
      const double time=k*dt;
      hexapod_gait::VelocityCommand command;
      // Operator forward LR/RR is model -X. No synthetic world/base feedback.
      if(time>=1. && time<drive_end) {command.forward=vx;command.lateral=vy;}
      const auto sample=k==0 ? gait.standing() : gait.update(dt,command);
      Json q=Json::array(),v=Json::array(),feet=Json::array(),contacts=Json::array();
      for(int leg=0;leg<6;++leg) {
        const auto id=static_cast<hexapod_model::Leg>(leg);
        hexapod_model::IkOptions options;options.position_tolerance=1e-7;options.max_joint_step=.05;
        const auto result=model.inverse_kinematics(id,sample.feet[leg].position,seed.segment<3>(3*leg),options);
        if(!result.converged()) {throw std::runtime_error("Wave gait IK failure leg "+std::to_string(leg));}
        seed.segment<3>(3*leg)=result.joint_positions;max_error=std::max(max_error,result.position_error);
        const auto jac=model.leg_jacobian(id,result.joint_positions);
        Eigen::JacobiSVD<Eigen::Matrix3d> svd(jac,Eigen::ComputeFullU|Eigen::ComputeFullV);
        if(svd.singularValues()[2]<1e-5) {throw std::runtime_error("Wave gait singular pose");}
        const Eigen::Vector3d dq=svd.solve(sample.feet[leg].velocity);
        for(int j=0;j<3;++j) {
          const int i=3*leg+j;const double position=(seed[i]*signs[i]+zeros[i])*180./pi,velocity=dq[j]*signs[i]*180./pi;
          if(position<lower[i]-1e-7||position>upper[i]+1e-7) {throw std::runtime_error("Wave gait exceeds motor limits joint "+std::to_string(i));}
          q.push_back(position);v.push_back(velocity);peak_velocity=std::max(peak_velocity,std::abs(velocity)*pi/180.);
        }
        feet.push_back({sample.feet[leg].position.x(),sample.feet[leg].position.y(),sample.feet[leg].position.z()});
        contacts.push_back(sample.feet[leg].contact);
      }
      knots.push_back({{"t",time},{"q",q},{"v",v},{"foot_m",feet},{"contacts",contacts}});
    }
    std::cout<<Json({{"solver","hexapod_model::RobotModel::inverse_kinematics"},{"gait","five_support_wave"},
      {"frame","base_link"},{"dt",dt},{"duration_sec",duration},{"drive_end_sec",drive_end},
      {"direction",direction},{"body_velocity_m_s",{vx,vy}},
      {"max_ik_error_m",max_error},{"peak_reference_velocity_rad_s",peak_velocity},{"knots",knots}}).dump()<<'\n';
  }catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}

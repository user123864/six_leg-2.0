// JSON adapter to the existing hexapod_model FK/IK. No ROS, CAN or motor IO.
#include <hexapod_model/robot_model.hpp>
#include <nlohmann/json.hpp>
#include <Eigen/SVD>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using Json=nlohmann::json;
constexpr double pi=3.14159265358979323846;
Eigen::Vector3d vector3(const Json & j) {
  if (!j.is_array() || j.size()!=3) {throw std::invalid_argument("Expected three values");}
  Eigen::Vector3d v(j.at(0).get<double>(),j.at(1).get<double>(),j.at(2).get<double>());
  if (!v.allFinite()) {throw std::invalid_argument("Nonfinite vector");}
  return v;
}
Json array(const Eigen::Vector3d & v) {return Json::array({v[0],v[1],v[2]});}
int main(int argc,char ** argv) {
  try {
    if (argc!=2) {throw std::invalid_argument("Expected expanded URDF path");}
    Json request;std::cin>>request;
    if(request.value("operation",std::string("plan"))=="fk_batch") {
      const auto & inputs=request.at("legs");
      if(!inputs.is_array() || inputs.size()>6) {throw std::invalid_argument("Expected up to six legs");}
      auto model=hexapod_model::RobotModel::from_urdf_file(argv[1]);
      Json feet=Json::object();
      const std::string names[]={"lf","lm","lr","rf","rm","rr"};
      for(const auto & input:inputs) {
        const std::string name=input.at("leg");
        int i=0;while(i<6 && names[i]!=name) {++i;}
        if(i==6 || feet.contains(name)) {throw std::invalid_argument("Unknown or duplicate leg");}
        const auto signs=vector3(input.at("directions"));
        for(int j=0;j<3;++j) {if(std::abs(signs[j])!=1.) {throw std::invalid_argument("Invalid direction");}}
        const Eigen::Vector3d angles=((vector3(input.at("start_deg"))*pi/180.-vector3(input.at("zeros_rad"))).cwiseQuotient(signs)).eval();
        feet[name]=array(model.forward_kinematics(static_cast<hexapod_model::Leg>(i),angles));
      }
      std::cout<<Json({{"frame","base_link"},{"feet_m",feet}}).dump()<<'\n';return 0;
    }
    const std::string leg=request.at("leg");
    const std::string legs[]={"lf","lm","lr","rf","rm","rr"};
    int index=0;while(index<6 && legs[index]!=leg) {++index;}
    if(index==6) {throw std::invalid_argument("Unknown leg");}
    const auto id=static_cast<hexapod_model::Leg>(index);
    auto model=hexapod_model::RobotModel::from_urdf_file(argv[1]);
    const auto start=vector3(request.at("start_deg"));
    const auto signs=vector3(request.at("directions"));
    const auto zeros=vector3(request.at("zeros_rad"));
    const auto lower=vector3(request.at("lower_deg"));
    const auto upper=vector3(request.at("upper_deg"));
    for(int j=0;j<3;++j) {if(std::abs(signs[j])!=1.) {throw std::invalid_argument("Invalid direction");}}
    Eigen::Vector3d q=((start*pi/180.-zeros).cwiseQuotient(signs)).eval();
    const auto origin=model.forward_kinematics(id,q);
    if(request.value("operation",std::string("plan"))=="fk") {
      std::cout<<Json({{"foot_m",array(origin)}}).dump()<<'\n';return 0;
    }
    const Eigen::Vector3d offset=vector3(request.at("offset_mm"))*.001;
    const double duration=request.at("duration_sec");
    const bool back=request.value("return_to_start",true);
    if(offset.norm()>0.10000001 || offset.norm()<.00001 || !std::isfinite(duration) || duration<1. || duration>180.) {
      throw std::invalid_argument("Foot offset must be 0.01..100 mm and duration 1..180 seconds");
    }
    constexpr int intervals=400;
    Json knots=Json::array();double maximum_error=0.,maximum_condition=0.;
    Json failure=nullptr,outbound=nullptr,last_valid=nullptr;
    hexapod_model::IkOptions options;options.max_joint_step=.05;options.position_tolerance=1e-7;
    for(int i=0;i<=intervals;++i) {
      const double time=duration*i/intervals;
      const double u=back ? (i<=intervals/2 ? 2.*i/intervals : 2.-2.*i/intervals) : double(i)/intervals;
      const double scale=u*u*u*(10.-15.*u+6.*u*u);
      const double rate=30.*u*u*(1.-u)*(1.-u)*(back ? (i<intervals/2 ? 2. : -2.) : 1.)/duration;
      const Eigen::Vector3d target=origin+scale*offset;
      const auto solution=model.inverse_kinematics(id,target,q,options);
      if(!solution.converged()) {
        const Eigen::Vector3d best_motor=solution.joint_positions.cwiseProduct(signs)*180./pi+zeros*180./pi;
        failure={{"reason","ik_not_converged"},{"sample",i},{"time_sec",time},
          {"motor_deg",array(best_motor)},{"target_foot_m",array(target)},
          {"solved_foot_m",array(model.forward_kinematics(id,solution.joint_positions))},
          {"position_error_m",solution.position_error},{"pose_converged",false}};break;
      }
      q=solution.joint_positions;
      const Eigen::Vector3d motor=q.cwiseProduct(signs)*180./pi+zeros*180./pi;
      if(i==(back ? intervals/2 : intervals)) {outbound=array(motor);}
      if((motor.array()<lower.array()-1e-8).any() || (motor.array()>upper.array()+1e-8).any()) {
        if(failure.is_null()) {
          for(int j=0;j<3;++j) {
            if(motor[j]<lower[j]-1e-8 || motor[j]>upper[j]+1e-8) {
              const std::string kinds[]={"coxa","femur","tibia"};
              failure={{"reason","motor_limit"},{"sample",i},{"time_sec",time},
                {"joint",leg+"_"+kinds[j]+"_joint"},{"angle_deg",motor[j]},
                {"lower_deg",lower[j]},{"upper_deg",upper[j]},
                {"motor_deg",array(motor)},{"target_foot_m",array(target)},
                {"solved_foot_m",array(model.forward_kinematics(id,q))},
                {"position_error_m",solution.position_error},{"pose_converged",true}};break;
            }
          }
        }
        // Finish only the offline geometry so the operator can see the requested
        // endpoint. A nonzero exit and invalid diagnostics forbid execution.
      }
      const auto jac=model.leg_jacobian(id,q);
      Eigen::JacobiSVD<Eigen::Matrix3d> svd(jac,Eigen::ComputeFullU|Eigen::ComputeFullV);
      const double condition=svd.singularValues()[0]/svd.singularValues()[2];
      if(!std::isfinite(condition) || condition>1000.) {
        failure={{"reason","singularity"},{"sample",i},{"time_sec",time},
          {"motor_deg",array(motor)},{"target_foot_m",array(target)},
          {"solved_foot_m",array(model.forward_kinematics(id,q))},
          {"position_error_m",solution.position_error},{"pose_converged",true},
          {"condition_number",std::isfinite(condition) ? Json(condition) : Json(nullptr)},
          {"condition_limit",1000.},{"minimum_singular_value",svd.singularValues()[2]}};break;
      }
      const Eigen::Vector3d velocity=svd.solve(rate*offset).cwiseProduct(signs)*180./pi;
      maximum_condition=std::max(maximum_condition,condition);
      maximum_error=std::max(maximum_error,solution.position_error);
      knots.push_back({{"t",time},{"q",array(motor)},{"v",array(velocity)},{"foot_m",array(target)}});
      if(failure.is_null()) {last_valid=knots.back();}
    }
    const bool complete=knots.size()==intervals+1;
    const bool valid=complete && failure.is_null();
    const Json end=complete ? knots.back().at("q") : Json(nullptr);
    Json endpoint_attempt=nullptr;
    if(!complete) {
      const Eigen::Vector3d endpoint_target=origin+offset;
      const auto endpoint=model.inverse_kinematics(id,endpoint_target,q,options);
      const Eigen::Vector3d endpoint_motor=endpoint.joint_positions.cwiseProduct(signs)*180./pi+zeros*180./pi;
      endpoint_attempt={{"converged",endpoint.converged()},{"motor_deg",array(endpoint_motor)},
        {"target_foot_m",array(endpoint_target)},
        {"solved_foot_m",array(model.forward_kinematics(id,endpoint.joint_positions))},
        {"position_error_m",endpoint.position_error},
        {"within_motor_limits",(endpoint_motor.array()>=lower.array()).all() && (endpoint_motor.array()<=upper.array()).all()}};
    }
    std::cout<<Json({{"solver","hexapod_model::RobotModel::inverse_kinematics"},
      {"frame","base_link"},{"leg",leg},{"duration_sec",duration},{"return_to_start",back},
      {"origin_m",array(origin)},{"offset_mm",array(offset*1000.)},{"knots",knots},
      {"outbound_deg",outbound},{"end_deg",end},
      {"endpoint_attempt",endpoint_attempt},{"sample_intervals",intervals},
      {"last_valid",last_valid},
      {"validation",{{"valid",valid},{"complete",complete},{"failure",failure}}},
      {"max_ik_error_m",maximum_error},{"max_jacobian_condition",maximum_condition}}).dump()<<'\n';
    if(!valid) {std::cerr<<"IK preview rejected: "<<failure.dump()<<'\n';return 2;}
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}

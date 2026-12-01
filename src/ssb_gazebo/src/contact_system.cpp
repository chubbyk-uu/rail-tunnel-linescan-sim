// Contact-driven front wheels; scan servo reads the two spring-loaded measuring-wheel encoders only.
#include <gz/msgs/stringmsg.pb.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/transport/Node.hh>
#include <iomanip>
#include <iostream>
#include <vector>

#include "assembly_check.hpp"
#include "capture_progress.hpp"
#include "control_math.hpp"
#include "ssb_core/optix_renderer.hpp"
#include "ssb_core/pipeline.hpp"
#include "ssb_core/session.hpp"
#include "world_check.hpp"

namespace ssb_gazebo {
class ContactSystem final : public gz::sim::System, public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate,public gz::sim::ISystemPostUpdate {
 public:
  ~ContactSystem() override {
    if(pipeline_) {try {if(!completion_.valid()){pipeline_->Finish();completion_=std::async(std::launch::async,[this]{return pipeline_->Wait();});} completion_.get();}
      catch(const std::exception& e){std::cerr<<"[contact] capture failed: "<<e.what()<<std::endl;}}
  }
  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& events) override {
    try {
      const char* cp=std::getenv("SSB_CONFIG"),*sp=std::getenv("SSB_SESSION");
      if(!cp||!sp)throw std::runtime_error("SSB_CONFIG and SSB_SESSION required");
      config_path_=cp;session_=sp;c_=ssb::Config::Load(cp);dynamics_only_=std::getenv("SSB_DYNAMICS_ONLY")!=nullptr;
      if (dynamics_only_ && std::getenv("SSB_EXIT_AFTER_DYNAMICS")) exit_events_ = &events;
      const auto curve = YAML::Load(c_.source_text)["motion"]["curve_dynamics"];
      if (curve) {
        if (!c_.distance_stop.Enabled()) throw std::runtime_error("curved alignment requires an encoder distance task");
        if (!dynamics_only_) {
          std::ifstream input(c_.optical_scene);
          nlohmann::json scene;
          if (!input || !(input >> scene) || !scene.contains("curve_frames"))
            throw std::runtime_error("curved capture requires a curved optical scene");
        }
        start_xy_yaw_ = curve["start_xy_yaw"].as<std::array<double, 3>>();
        drive_half_span_ = curve["drive_half_span_m"].as<double>();
        for (const auto& knot : curve["curvature_knots"]) curvature_.push_back(knot.as<std::array<double, 2>>());
        if (curvature_.size() < 2 || !std::isfinite(drive_half_span_) || drive_half_span_ <= 0)
          throw std::runtime_error("invalid curved drive geometry");
        for (std::size_t i = 0; i < curvature_.size(); ++i) {
          const auto [station, k] = curvature_[i];
          if (!std::isfinite(station) || !std::isfinite(k) || std::abs(k) * drive_half_span_ >= 1 ||
              (i && station <= curvature_[i - 1][0]))
            throw std::runtime_error("invalid curved drive curvature knots");
        }
      } else {
        start_xy_yaw_[0] = c_.start_x_m;
      }
      if (const char* topic = std::getenv("SSB_MISSION_STATUS_TOPIC"))
        status_pub_ = transport_.Advertise<gz::msgs::StringMsg>(topic);
      gz::sim::Model model(entity);base_=gz::sim::Link(model.LinkByName(ecm,"base"));base_.EnableVelocityChecks(ecm,true);
      CheckAssembly(model,ecm,c_);
      car_=model;
      for(const char* n:{"odometer_suspension","wheel_joint_1_suspension","wheel_joint_2_suspension","wheel_joint_3_suspension"}){
        gz::sim::Joint j(model.JointByName(ecm,n));if(!j.Valid(ecm))continue;j.EnablePositionCheck(ecm,true);springs_.push_back(j);}
      auto joint=[&](std::string name){gz::sim::Joint j(model.JointByName(ecm,name));if(!j.Valid(ecm))throw std::runtime_error("missing joint "+name);j.EnablePositionCheck(ecm,true);j.EnableVelocityCheck(ecm,true);return j;};
      for(int i=0;i<2;++i){enc_[i]=joint(sdf->Get<std::string>(i?"right_encoder":"left_encoder"));drive_[i]=joint(sdf->Get<std::string>(i?"right_drive":"left_drive"));diameter_[i]=sdf->Get<double>(i?"right_diameter":"left_diameter");}
      for(int i=0;i<2;++i){slide_[i]=joint(i?"measure_right_slide":"measure_left_slide");rear_[i]=joint(i?"wheel_joint_2":"odometer");}
      drive_diameter_=sdf->Get<double>("drive_diameter");settle_=sdf->Get<double>("settle_s");
      if(!c_.contact_enabled || std::abs(diameter_[0]-c_.odo_left_calibrated)>1e-12 || std::abs(diameter_[1]-c_.odo_right_calibrated)>1e-12)throw std::runtime_error("contact world/config mismatch");
      scan_=joint("scan");scan_.ResetPosition(ecm,{c_.start_theta_rad});
      counts_per_rad_=c_.odo_ppr*c_.odo_edges_per_cycle*c_.odo_gear_ratio/(2*M_PI);
      target_theta_=c_.start_theta_rad;
      log_root_=session_+"_dynamics";
      if(std::filesystem::exists(log_root_))throw std::runtime_error("diagnostics already exist");
      std::filesystem::create_directories(log_root_+"/metadata");std::filesystem::create_directories(log_root_+"/evaluation");
      obs_.open(log_root_+"/metadata/encoders.csv");truth_.open(log_root_+"/evaluation/contact.csv");
      obs_<<std::setprecision(17)<<"t,count_left,count_right,s_hat,theta_target,scan,scan_rate,torque_left,torque_right,command_speed,encoder_speed\n";
      truth_<<std::setprecision(17)<<"t,x,y,z,roll,pitch,yaw,vx,vy,vz,left_angle,right_angle,left_rate,right_rate,scan,scan_rate,"
              "measure_slide_left,measure_slide_right"
            <<(springs_.empty()?"":",suspension_rear_left,suspension_front_left,suspension_rear_right,suspension_front_right")<<"\n";
      if (dynamics_only_ && std::getenv("SSB_TRACE_WHEEL_CONTACTS")) {
        for (const auto entity : model.Links(ecm)) {
          const gz::sim::Link link(entity);
          for (const char* kind : {"tread_contact", "guide_contact"}) {
            const auto collision = link.CollisionByName(ecm, kind);
            if (collision == gz::sim::kNullEntity) continue;
            ecm.CreateComponent(collision, gz::sim::components::ContactSensorData());
            traced_wheels_.emplace_back(collision, link.Name(ecm).value());
          }
        }
        contacts_.open(log_root_ + "/evaluation/wheel_contacts.csv");
        if (!contacts_ || traced_wheels_.empty()) throw std::runtime_error("cannot trace wheel contacts");
        contacts_ << std::setprecision(12) << "t,wheel,other,x,y,z,nx,ny,nz,depth,fx,fy,fz\n";
      }
      std::cout<<"[contact] front drive, sprung measuring-wheel encoders; no world joint; diagnostics "<<log_root_<<std::endl;
    }catch(const std::exception& e){std::cerr<<"[contact] "<<e.what()<<std::endl;std::_Exit(2);}
  }
  void PreUpdate(const gz::sim::UpdateInfo& info,gz::sim::EntityComponentManager& ecm) override {
    if(info.paused)return;
    if(finished_) {
      scan_.SetVelocity(ecm,{0});
      SetDriveSpeed(ecm,0.);
      return;
    }
    const double dt=std::chrono::duration<double>(info.dt).count(),t=std::chrono::duration<double>(info.simTime).count()-settle_;
    if(std::abs(dt-c_.sample_period_s)>1e-10) {
      StopCapture("contact physics step changed during acquisition");
      return;
    }
    if(!world_checked_){
      // Models after the vehicle in the SDF do not exist yet during Configure.
      try{
        CheckTrackAndWheels(car_,ecm,c_.source_text);
        // Physical-world manifest beside the world: rails, wheel radii and springs as generated.
        const char* world=std::getenv("SSB_WORLD");
        if(!world)throw std::runtime_error("SSB_WORLD required for the physical-world check");
        world_path_=world;
        const auto manifest_path=world_path_.parent_path()/"physical_manifest.json";
        if(!std::filesystem::exists(manifest_path))
          throw std::runtime_error("physical-world manifest missing beside "+world_path_.string()+"; regenerate the world");
        std::ifstream in(manifest_path);nlohmann::json manifest;in>>manifest;
        images_=CheckPhysicalManifest(car_,ecm,c_.source_text,manifest);
        SnapshotPhysical(world_path_,config_path_,images_,log_root_+"/evaluation/physical");
        // Encoder distance is relative: a world spawned elsewhere would scan the wrong place.
        const auto start = gz::sim::worldPose(base_.Entity(), ecm);
        const auto& [x, y, yaw] = start_xy_yaw_;
        if (std::abs(start.Pos().X() - x) > 1e-3 ||
            (!curvature_.empty() && (std::abs(start.Pos().Y() - y) > 1e-3 ||
                                     std::abs(std::remainder(start.Rot().Yaw() - yaw, 2 * M_PI)) > 1e-6)))
          throw std::runtime_error("vehicle start position differs between world and capture configuration");
      }
      catch(const std::exception& e){std::cerr<<"[contact] "<<e.what()<<std::endl;std::_Exit(2);}
      world_checked_=true;
    }
    if(t<0){SetDriveSpeed(ecm,0.);scan_.SetVelocity(ecm,{0});return;}
    if(!started_){
      for(int i=0;i<2;++i){auto p=enc_[i].Position(ecm);if(!p||p->empty())return;zero_[i]=static_cast<long long>(std::floor(p->front()*counts_per_rad_));}
      started_=true;
      if(!dynamics_only_) {try {StartPipeline();SnapshotPhysical(world_path_,config_path_,images_,session_+"/evaluation/physical");}
        catch(const std::exception& e){std::cerr<<"[contact] "<<e.what()<<std::endl;std::_Exit(2);}}
    }
    double s=0;
    encoder_speed_=0.;
    for(int i=0;i<2;++i) {
      const auto p=enc_[i].Position(ecm),v=enc_[i].Velocity(ecm);
      if(!HasValues(p,v) || !std::isfinite(p->front()) || !std::isfinite(v->front())) {
        StopCapture("encoder position or rate unavailable during acquisition");return;
      }
      count_[i]=static_cast<long long>(std::floor(p->front()*counts_per_rad_))-zero_[i];
      s+=.5*count_[i]/counts_per_rad_*diameter_[i]/2;
      encoder_speed_+=.5*v->front()*diameter_[i]/2;
    }
    s_hat_=s;
    auto p=scan_.Position(ecm);if(p&&!p->empty()){
      const double command=servo_.Update(s_hat_,p->front(),dt,c_.start_theta_rad,c_.advance_per_rev_m);
      target_theta_=servo_.Target();
      scan_.SetVelocity(ecm,{command});
    } else {StopCapture("scan position unavailable during acquisition");return;}
    const double cruise=c_.advance_per_rev_m*c_.NominalOmega()/(2*M_PI);
    if(c_.distance_stop.Enabled()) {
      if(t>=c_.distance_stop.timeout_s) {
        StopCapture("encoder distance task timed out before target and parking");return;
      }
      const auto rate=scan_.Velocity(ecm);
      // The servo is forward-only. Keep its existing 12 mrad tracking tolerance;
      // forcing exact angular equality at rest would require a reverse exposure.
      const bool parked=HasValues(rate) && std::abs(target_theta_-p->front())<.012 &&
                        std::abs(rate->front())<.01;
      command_speed_=distance_controller_.Update(c_.distance_stop,cruise,t,s_hat_,encoder_speed_,dt,parked);
    } else {
      command_speed_=t<=c_.profile.back()[0] ? cruise*ssb::EvaluateProfile(c_.profile,t).factor : 0.;
    }
    SetDriveSpeed(ecm,command_speed_);
  }
  void PostUpdate(const gz::sim::UpdateInfo& info,const gz::sim::EntityComponentManager& ecm) override {
    PublishStatus(info, ecm);
    if(info.paused||finished_)return;
    const double t=std::chrono::duration<double>(info.simTime).count()-settle_;
    auto pose=gz::sim::worldPose(base_.Entity(),ecm);auto linear=base_.WorldLinearVelocity(ecm);
    auto a=enc_[0].Position(ecm),b=enc_[1].Position(ecm),av=enc_[0].Velocity(ecm),bv=enc_[1].Velocity(ecm),th=scan_.Position(ecm),w=scan_.Velocity(ecm);
    if(!linear || !HasValues(a,b,av,bv,th,w)) {
      if(started_) StopCapture("joint position or velocity unavailable during acquisition");
      return;
    }
    const auto angular=base_.WorldAngularVelocity(ecm);
    if(started_ && !angular) {
      StopCapture("body angular velocity unavailable during acquisition");
      return;
    }
    auto rpy=pose.Rot().Euler();
    truth_<<t<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Pos().Z()<<','<<rpy.X()<<','<<rpy.Y()<<','<<rpy.Z()<<','<<linear->X()<<','<<linear->Y()<<','<<linear->Z()<<','<<a->front()<<','<<b->front()<<','<<av->front()<<','<<bv->front()<<','<<th->front()<<','<<w->front();
    for(const auto& j:slide_){auto q=j.Position(ecm);truth_<<','<<(q&&!q->empty()?q->front():std::nan(""));}
    for(const auto& j:springs_){auto q=j.Position(ecm);truth_<<','<<(q&&!q->empty()?q->front():std::nan(""));}
    truth_<<'\n';
    if(started_){
      if (contacts_.is_open()) TraceContacts(t, ecm);
      obs_<<t<<','<<count_[0]<<','<<count_[1]<<','<<s_hat_<<','<<target_theta_<<','<<th->front()<<','<<w->front()<<','<<torque_[0]<<','<<torque_[1]<<','<<command_speed_<<','<<encoder_speed_<<'\n';
      if(pipeline_) {
        ssb::PoseSample sample{t,pose.Pos().X(),linear->X(),th->front(),w->front(),a->front(),av->front()};
        sample.body_valid=1;sample.y=pose.Pos().Y();sample.z=pose.Pos().Z();
        sample.roll=rpy.X();sample.pitch=rpy.Y();sample.yaw=rpy.Z();sample.vy=linear->Y();sample.vz=linear->Z();
        if(angular){
          const auto rates=EulerRates(sample.pitch,sample.yaw,{angular->X(),angular->Y(),angular->Z()});
          sample.roll_rate=rates[0];sample.pitch_rate=rates[1];sample.yaw_rate=rates[2];
        }
        sample.right_wheel=b->front();sample.right_wheel_omega=bv->front();
        pipeline_->Push(sample);
      }
    }
    if(c_.distance_stop.Enabled() ? distance_controller_.Complete() : t>=c_.profile.back()[0]){
      finished_=true;obs_.close();truth_.close();
      if (contacts_.is_open()) contacts_.close();
      nlohmann::json summary={{"complete",true},{"end_s",t},{"s_hat",s_hat_},{"end_x",pose.Pos().X()},{"start_x",c_.start_x_m},
        {"end_y",pose.Pos().Y()},{"end_z",pose.Pos().Z()},{"encoder_counts",{count_[0],count_[1]}},{"layout","front-drive/measuring-wheel-encoders"},
        {"config",ssb::FileIdentity(config_path_)},{"mode","rigid friction contact"}};
      summary["completion_basis"]=c_.distance_stop.Enabled()?"dual_encoder_distance_and_park":"timed_profile";
      if(c_.distance_stop.Enabled()) {
        summary["requested_estimated_m"]=c_.distance_stop.target_m;
        summary["encoder_speed_m_s"]=encoder_speed_;
        summary["command_speed_m_s"]=command_speed_;
      }
      if (!curvature_.empty()) {
        summary["start_x"] = start_xy_yaw_[0];
        summary["start_y"] = start_xy_yaw_[1];
        summary["start_station_m"] = c_.start_x_m;
      }
      ssb::WriteJsonAtomic(log_root_+"/summary.json",summary);
      if(pipeline_) {
        if(c_.distance_stop.Enabled()) pipeline_->FinishDistanceMotion(s_hat_,encoder_speed_);
        else pipeline_->Finish();
        completion_=std::async(std::launch::async,[this]{return pipeline_->Wait();});
      }
      std::cout<<"[contact] motion complete "<<summary.dump()<<std::endl;
      if (exit_events_) exit_events_->Emit<gz::sim::events::Stop>();
    }
  }
 private:
  void TraceContacts(double t, const gz::sim::EntityComponentManager& ecm) {
    for (const auto& [entity, wheel] : traced_wheels_) {
      const auto* data = ecm.Component<gz::sim::components::ContactSensorData>(entity);
      if (!data) continue;
      for (const auto& contact : data->Data().contact()) {
        const bool first = contact.collision1().id() == entity;
        const auto& other = first ? contact.collision2() : contact.collision1();
        const int count = std::min({contact.position_size(), contact.normal_size(), contact.depth_size()});
        for (int i = 0; i < count; ++i) {
          const auto& p = contact.position(i);
          const auto& n = contact.normal(i);
          contacts_ << t << ',' << wheel << ',' << other.name() << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
                    << n.x() << ',' << n.y() << ',' << n.z() << ',' << contact.depth(i) << ',';
          if (i < contact.wrench_size()) {
            const auto& w = contact.wrench(i);
            const auto& f = (first ? w.body_1_wrench() : w.body_2_wrench()).force();
            contacts_ << f.x() << ',' << f.y() << ',' << f.z();
          } else {
            contacts_ << "nan,nan,nan";
          }
          contacts_ << '\n';
        }
      }
    }
  }

  void StopCapture(const std::string& error) {
    if(finished_) return;
    runtime_error_=error;
    finished_=true;
    obs_.close();
    truth_.close();
    if (contacts_.is_open()) contacts_.close();
    if(pipeline_) {
      pipeline_->Finish(error);
      completion_=std::async(std::launch::async,[this]{return pipeline_->Wait();});
    }
    // Diagnostic persistence must not prevent raw capture from draining.
    try {
      ssb::WriteJsonAtomic(log_root_+"/summary.json", {{"complete",false},{"error",error}});
    } catch(const std::exception& diagnostic_error) {
      std::cerr<<"[contact] cannot commit failure diagnostic: "<<diagnostic_error.what()<<std::endl;
    }
    std::cerr<<"[contact] "<<error<<"; draining accepted input"<<std::endl;
  }
  void PublishStatus(const gz::sim::UpdateInfo& info,
                     const gz::sim::EntityComponentManager& ecm) {
    if (!status_pub_) return;
    const auto now = std::chrono::steady_clock::now();
    // 30 Hz, the RViz frame rate: vehicle motion in RViz must not step visibly.
    if (now - last_status_ < std::chrono::milliseconds(33)) return;
    last_status_ = now;
    const auto pose = gz::sim::worldPose(base_.Entity(), ecm);
    const auto& p = pose.Pos(); const auto& q = pose.Rot();
    auto position = [&](const gz::sim::Joint& joint) {
      const auto value = joint.Position(ecm);
      return value && !value->empty() ? value->front() : 0.;
    };
    auto rate = scan_.Velocity(ecm);
    auto velocity = base_.WorldLinearVelocity(ecm);
    nlohmann::json status = {
      {"session", session_},
      {"sim_time", std::chrono::duration<double>(info.simTime).count()},
      {"paused", info.paused}, {"started", started_}, {"motion_complete", finished_ && runtime_error_.empty()},
      {"s_hat", s_hat_}, {"scan", position(scan_)},
      {"estimated_speed_m_s",encoder_speed_},{"command_speed_m_s",command_speed_},
      {"scan_rate", rate && !rate->empty() ? rate->front() : 0.},
      {"speed", velocity ? velocity->X() : 0.},
      {"base_pose", {p.X(), p.Y(), p.Z(), q.X(), q.Y(), q.Z(), q.W()}},
      {"wheel_angles", {position(rear_[0]), position(drive_[0]),
                         position(rear_[1]), position(drive_[1])}},
      {"measure_angles", {position(enc_[0]), position(enc_[1])}},
      {"measure_slides", {position(slide_[0]), position(slide_[1])}},
      {"suspension", [&]{nlohmann::json v=nlohmann::json::array();for(const auto& j:springs_)v.push_back(position(j));return v;}()},
      {"capture", pipeline_ ? pipeline_->Progress() : nlohmann::json::object()}};
    if(!runtime_error_.empty()) {
      status["capture"]["failed"]=true;
      status["capture"]["error"]=runtime_error_;
    }
    gz::msgs::StringMsg message; message.set_data(status.dump());
    status_pub_.Publish(message);
  }
  bool SetDriveSpeed(gz::sim::EntityComponentManager& ecm,double speed) {
    double rates[2]{};
    for (int i=0;i<2;++i) {
      const auto velocity=drive_[i].Velocity(ecm);
      if (!HasValues(velocity) || !std::isfinite(velocity->front())) {
        for (auto& drive:drive_) drive.SetForce(ecm,{0});
        if (started_ && !finished_) StopCapture("drive velocity unavailable during acquisition");
        return false;
      }
      rates[i]=velocity->front();
    }
    double differential = 0.;
    if (!curvature_.empty()) {
      // For lateral offset n, the local rail speed is centreline speed times (1 - k*n).
      const double station = std::clamp(c_.start_x_m + s_hat_, curvature_.front()[0], curvature_.back()[0]);
      const auto next = std::upper_bound(curvature_.begin() + 1, curvature_.end() - 1, station,
                                         [](double s, const auto& knot) { return s < knot[0]; });
      const auto [a, ka] = *(next - 1);
      const auto [b, kb] = *next;
      differential = drive_half_span_ * (ka + (kb - ka) * (station - a) / (b - a));
    }
    for (int i=0;i<2;++i) {
      const double wheel_speed = speed * (1 + (i ? differential : -differential));
      torque_[i] = drive_controller_[i].Update(2 * wheel_speed / drive_diameter_, rates[i], c_.sample_period_s);
      drive_[i].SetForce(ecm,{torque_[i]});
    }
    return true;
  }
  void StartPipeline(){
    auto renderer=std::make_unique<ssb::OptixRenderer>(c_,ssb::DefaultPtxPath(),c_.batch_rows);
    ssb::PipelineOptions options{session_,{"gz-contact",config_path_},"gazebo_contact"};options.inputs["config"]=ssb::FileIdentity(config_path_);
    if(const char* p=std::getenv("SSB_WORLD"))options.inputs["world"]=ssb::FileIdentity(p);
    options.planned_end_s=c_.profile.back()[0];pipeline_=std::make_unique<ssb::Pipeline>(c_,std::move(renderer),options);
    if (const char* topic = std::getenv("SSB_MISSION_STATUS_TOPIC"))
      capture_progress_ = std::make_unique<CaptureProgress>(*pipeline_, session_, std::string(topic)+"/capture");
  }
  ssb::Config c_;gz::sim::Joint enc_[2],drive_[2],slide_[2],rear_[2],scan_;gz::sim::Link base_;
  std::vector<gz::sim::Joint> springs_;
  gz::sim::Model car_;bool world_checked_=false;std::filesystem::path world_path_;std::vector<std::string> images_;  // rear-left, front-left, rear-right, front-right
  gz::transport::Node transport_;
  gz::sim::EventManager* exit_events_ = nullptr;
  gz::transport::Node::Publisher status_pub_;
  std::chrono::steady_clock::time_point last_status_{};
  std::string config_path_,session_,log_root_,runtime_error_;std::ofstream obs_,truth_;
  std::vector<std::pair<gz::sim::Entity, std::string>> traced_wheels_;
  std::ofstream contacts_;
  std::unique_ptr<ssb::Pipeline> pipeline_;std::future<nlohmann::json> completion_;
  std::unique_ptr<CaptureProgress> capture_progress_;  // destroyed before pipeline_
  ScanServo servo_;
  DistanceController distance_controller_;
  DriveController drive_controller_[2];
  std::vector<std::array<double, 2>> curvature_;
  std::array<double, 3> start_xy_yaw_{};
  double drive_half_span_ = 0.;
  double encoder_speed_=0.,command_speed_=0.;
  double diameter_[2]{},drive_diameter_=0,settle_=2,counts_per_rad_=0,torque_[2]{},s_hat_=0,target_theta_=0;
  long long count_[2]{},zero_[2]{};bool started_=false,finished_=false,dynamics_only_=false;
};
}
GZ_ADD_PLUGIN(ssb_gazebo::ContactSystem,gz::sim::System,ssb_gazebo::ContactSystem::ISystemConfigure,
 ssb_gazebo::ContactSystem::ISystemPreUpdate,ssb_gazebo::ContactSystem::ISystemPostUpdate)

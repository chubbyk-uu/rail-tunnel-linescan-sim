#include "ssb_core/config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "ssb_core/sha256.hpp"

namespace ssb {
namespace {

constexpr double kPi = 3.14159265358979323846;
double Deg(double d) { return d * kPi / 180.0; }

YAML::Node Require(const YAML::Node& parent, const std::string& key, const std::string& path) {
  const YAML::Node node = parent[key];
  if (!node) throw std::runtime_error("config: missing " + path + key);
  return node;
}

template <class T>
T Get(const YAML::Node& parent, const std::string& key, const std::string& path) {
  try {
    return Require(parent, key, path).as<T>();
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("config: bad value for " + path + key + ": " + e.what());
  }
}

void Check(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error("config: " + what);
}

bool Finite(std::initializer_list<double> values) {
  for (double v : values)
    if (!std::isfinite(v)) return false;
  return true;
}

}  // namespace

Config Config::Load(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("config: cannot open " + path.string());
  std::stringstream buffer;
  buffer << in.rdbuf();
  Config c = Parse(buffer.str());
  if (!c.optical_scene.empty()) c.optical_scene = std::filesystem::weakly_canonical(path.parent_path() / c.optical_scene);
  return c;
}

Config Config::Parse(const std::string& text) {
  const YAML::Node root = YAML::Load(text);
  Check(Get<std::string>(root, "schema", "") == "ssb.config.v1", "unsupported schema");
  Config c;
  c.source_text = text;
  c.source_sha256 = Sha256Hex(text.data(), text.size());

  const auto tunnel = Require(root, "tunnel", "");
  c.tunnel_radius_m = Get<double>(tunnel, "radius_m", "tunnel.");
  c.tunnel_axis_z_m = Get<double>(tunnel, "axis_z_m", "tunnel.");
  c.tunnel_x_min_m = Get<double>(tunnel, "x_min_m", "tunnel.");
  c.tunnel_x_max_m = Get<double>(tunnel, "x_max_m", "tunnel.");
  const auto robot = Require(root, "robot", "");
  c.base_reference_z_m = Get<double>(robot, "base_reference_z_m", "robot.");
  c.scan_axis_height_m = Get<double>(robot, "scan_axis_height_m", "robot.");

  const auto enc = Require(root, "scan_encoder", "");
  c.scan_ppr = Get<int>(enc, "ppr", "scan_encoder.");
  c.scan_edges_per_cycle = Get<int>(enc, "edges_per_cycle", "scan_encoder.");

  const auto res = Require(root, "rescaler", "");
  c.rescale_multiply = Get<int>(res, "multiply", "rescaler.");
  c.rescale_divide = Get<int>(res, "divide", "rescaler.");
  c.rescale_max_period_s = Get<double>(res, "max_period_s", "rescaler.");

  const auto cam = Require(root, "camera", "");
  c.width = Get<int>(cam, "width", "camera.");
  c.pixel_pitch_m = Get<double>(cam, "pixel_pitch_m", "camera.");
  c.fov_at_nominal_m = Get<double>(cam, "fov_at_nominal_m", "camera.");
  c.nominal_distance_m = Get<double>(cam, "nominal_distance_m", "camera.");
  c.exposure_s = Get<double>(cam, "exposure_s", "camera.");
  c.trigger_delay_s = Get<double>(cam, "trigger_delay_s", "camera.");
  c.max_line_rate_hz = Get<double>(cam, "max_line_rate_hz", "camera.");

  const auto gate = Require(root, "gate", "");
  c.gate_start_rad = Deg(Get<double>(gate, "start_deg", "gate."));
  c.gate_end_rad = Deg(Get<double>(gate, "end_deg", "gate."));

  const auto odo = Require(root, "odometer", "");
  c.odo_ppr = Get<int>(odo, "ppr", "odometer.");
  c.odo_edges_per_cycle = Get<int>(odo, "edges_per_cycle", "odometer.");
  c.odo_gear_ratio = Get<double>(odo, "gear_ratio", "odometer.");

  const auto motion = Require(root, "motion", "");
  c.line_rate_hz = Get<double>(motion, "line_rate_hz", "motion.");
  c.advance_per_rev_m = Get<double>(motion, "advance_per_rev_m", "motion.");
  c.start_theta_rad = Deg(Get<double>(motion, "start_theta_deg", "motion."));
  c.start_x_m = Get<double>(motion, "start_x_m", "motion.");
  c.sample_period_s = Get<double>(motion, "sample_period_s", "motion.");
  if (const auto stop=motion["distance_stop"]) {
    auto& d=c.distance_stop;
    d.target_m=Get<double>(stop,"target_m","motion.distance_stop.");
    Check(d.target_m>0,"distance stop target must be positive");
    d.ramp_s=Get<double>(stop,"ramp_s","motion.distance_stop.");
    d.brake_distance_m=Get<double>(stop,"brake_distance_m","motion.distance_stop.");
    d.tolerance_m=Get<double>(stop,"tolerance_m","motion.distance_stop.");
    d.speed_tolerance_m_s=Get<double>(stop,"speed_tolerance_m_s","motion.distance_stop.");
    d.hold_s=Get<double>(stop,"hold_s","motion.distance_stop.");
    d.timeout_s=Get<double>(stop,"timeout_s","motion.distance_stop.");
  }
  for (const auto& knot : Require(motion, "profile", "motion.")) {
    Check(knot.IsSequence() && knot.size() == 2, "motion.profile entries must be [time_s, factor]");
    c.profile.push_back({knot[0].as<double>(), knot[1].as<double>()});
  }

  const auto truth = Require(root, "truth", "");
  c.truth.optical_key = truth["optical_key"] ? truth["optical_key"].as<std::string>() : RandomKeyHex();
  c.truth.lens_k1 = truth["lens_k1"] ? truth["lens_k1"].as<double>() : 0;
  c.truth.wheel_diameter_m = Get<double>(truth, "wheel_diameter_m", "truth.");
  c.truth.scan_encoder_zero_rad = Deg(Get<double>(truth, "scan_encoder_zero_deg", "truth."));
  c.truth.gate_start_offset_rad = Deg(Get<double>(truth, "gate_start_offset_deg", "truth."));
  c.truth.gate_end_offset_rad = Deg(Get<double>(truth, "gate_end_offset_deg", "truth."));
  c.truth.head_mount_x_m = Get<double>(truth, "head_mount_x_m", "truth.");
  const auto mount = Require(truth, "mount", "truth.");
  auto& m = c.truth.mount;
  m.e_m = Get<double>(mount, "e_m", "truth.mount.");
  m.tangential_m = Get<double>(mount, "tangential_m", "truth.mount.");
  m.dy_m = Get<double>(mount, "dy_m", "truth.mount.");
  m.dz_m = Get<double>(mount, "dz_m", "truth.mount.");
  m.tilt_y_rad = Get<double>(mount, "tilt_y_rad", "truth.mount.");
  m.tilt_z_rad = Get<double>(mount, "tilt_z_rad", "truth.mount.");
  m.twist_rad = Get<double>(mount, "twist_rad", "truth.mount.");

  if (const auto node = truth["sensor_noise"]) {
    Check(Get<std::string>(node,"model","truth.sensor_noise.")=="shot_read_prnu_v1", "unsupported sensor noise model");
    auto& noise = c.truth.sensor_noise;
    noise.enabled = Get<bool>(node,"enabled","truth.sensor_noise.");
    noise.pattern_seed = Get<uint64_t>(node,"pattern_seed","truth.sensor_noise.");
    noise.realization_seed = Get<uint64_t>(node,"realization_seed","truth.sensor_noise.");
    noise.electrons_per_dn = Get<float>(node,"electrons_per_dn","truth.sensor_noise.");
    noise.read_noise_e = Get<float>(node,"read_noise_e","truth.sensor_noise.");
    noise.dark_current_e_per_s = Get<float>(node,"dark_current_e_per_s","truth.sensor_noise.");
    noise.bias_dn = Get<float>(node,"bias_dn","truth.sensor_noise.");
    noise.prnu_fraction = Get<float>(node,"prnu_fraction","truth.sensor_noise.");
  }

  const auto cal = Require(root, "calibration", "");
  c.calibration.wheel_diameter_m = Get<double>(cal, "wheel_diameter_m", "calibration.");
  c.calibration.radius_m = Get<double>(cal, "radius_m", "calibration.");
  c.calibration.head_mount_x_m = Get<double>(cal, "head_mount_x_m", "calibration.");

  c.contact_enabled=root["contact"] && root["contact"]["enabled"] && root["contact"]["enabled"].as<bool>();
  // Contact mode odometry runs on dedicated measuring wheels, not the running-wheel diameter.
  if(c.contact_enabled)Check(cal["odo_left_diameter_m"] && cal["odo_right_diameter_m"] && truth["odo_left_diameter_m"] &&
                             truth["odo_right_diameter_m"],"contact mode requires explicit truth/calibration odo_left/right_diameter_m");
  c.odo_left_calibrated=cal["odo_left_diameter_m"]?cal["odo_left_diameter_m"].as<double>():c.calibration.wheel_diameter_m;
  c.odo_right_calibrated=cal["odo_right_diameter_m"]?cal["odo_right_diameter_m"].as<double>():c.calibration.wheel_diameter_m;
  c.odo_left_true=truth["odo_left_diameter_m"]?truth["odo_left_diameter_m"].as<double>():c.truth.wheel_diameter_m;
  c.odo_right_true=truth["odo_right_diameter_m"]?truth["odo_right_diameter_m"].as<double>():c.truth.wheel_diameter_m;
  const auto render = Require(root, "render", "");
  c.batch_rows = Get<int>(render, "batch_rows", "render.");
  c.debug_column_stride = Get<int>(render, "debug_column_stride", "render.");
  c.max_queued_batches = Get<int>(render, "max_queued_batches", "render.");
  c.debug_delay_per_batch_s = Get<double>(render, "debug_delay_per_batch_s", "render.");
  if (render["optical_scene"]) c.optical_scene = render["optical_scene"].as<std::string>();
  Check(c.optical_scene.empty() || bool(truth["optical_key"]),
        "textured capture requires persistent truth.optical_key; regenerate the optical/demo configuration");

  const auto storage = Require(root, "storage", "");
  c.block_rows = Get<int>(storage, "block_rows", "storage.");
  c.write_queue_bytes = Get<size_t>(storage, "write_queue_bytes", "storage.");

  if (const auto task=root["mission"]) {
    Check(task["inspection_x_m"] && task["inspection_x_m"].size()==2,"mission requires two inspection bounds");
    c.mission={{"inspection_x_m",{task["inspection_x_m"][0].as<double>(),task["inspection_x_m"][1].as<double>()}},
               {"vehicle_half_length_m",Get<double>(task,"vehicle_half_length_m","mission.")},
               {"safety_margin_m",Get<double>(task,"safety_margin_m","mission.")},
               {"minimum_distance_m",Get<double>(task,"minimum_distance_m","mission.")}};
  }

  if (const auto target = root["inspection"]) {
    Check(Get<std::string>(target,"schema","inspection.")=="ssb.wall_target.v1", "unsupported inspection schema");
    Check(target["target_x_m"] && target["target_x_m"].size()==2 && target["theta_rad"] && target["theta_rad"].size()==2,
          "inspection requires two target positions and two arc angles");
    c.inspection={{"schema","ssb.wall_target.v1"},
                  {"target_x_m",{target["target_x_m"][0].as<double>(),target["target_x_m"][1].as<double>()}},
                  {"theta_rad",{target["theta_rad"][0].as<double>(),target["theta_rad"][1].as<double>()}},
                  {"grid_pitch_m",Get<double>(target,"grid_pitch_m","inspection.")},
                  {"guard_m",Get<double>(target,"guard_m","inspection.")}};
    if (target["relative_encoder_scale_bound_fraction"]) {
      const double bound = target["relative_encoder_scale_bound_fraction"].as<double>();
      Check(std::isfinite(bound) && bound >= 0. && bound <= .03,
            "inspection relative encoder scale bound must be within 3 percent");
      c.inspection["relative_encoder_scale_bound_fraction"] = bound;
    }
  }

  c.Validate();
  return c;
}

void Config::Validate() const {
  if(!mission.is_null()) {
    const double lo=mission.at("inspection_x_m")[0],hi=mission.at("inspection_x_m")[1];
    const double half=mission.at("vehicle_half_length_m"),margin=mission.at("safety_margin_m");
    const double minimum=mission.at("minimum_distance_m");
    Check(Finite({lo,hi,half,margin,minimum}) && lo<hi && half>0 && margin>=0 && minimum>=1 && hi-lo>=minimum,
          "invalid public mission bounds or envelope");
    Check(lo>=tunnel_x_min_m && hi<=tunnel_x_max_m,"mission bounds outside constructed tunnel");
  }
  if (!inspection.is_null()) {
    const double x0=inspection.at("target_x_m")[0],x1=inspection.at("target_x_m")[1];
    const double a=inspection.at("theta_rad")[0],b=inspection.at("theta_rad")[1];
    const double pitch=inspection.at("grid_pitch_m"),guard=inspection.at("guard_m");
    Check(Finite({x0,x1,a,b,pitch,guard})&&x0<x1&&a<b&&b-a<=2*kPi&&pitch>0&&guard>0,
          "invalid public wall target");
    Check(x0>=tunnel_x_min_m&&x1<=tunnel_x_max_m,"wall target outside tunnel bounds");
    const double bound = inspection.value("relative_encoder_scale_bound_fraction", 0.);
    Check(std::isfinite(bound) && bound >= 0. && bound <= .03,
          "inspection relative encoder scale bound must be within 3 percent");
  }
  Check(Finite({base_reference_z_m,scan_axis_height_m}) && base_reference_z_m>0 && scan_axis_height_m>0,
        "invalid robot base reference or scan axis height");
  const auto& noise = truth.sensor_noise;
  Check(Finite({noise.electrons_per_dn,noise.read_noise_e,noise.dark_current_e_per_s,noise.bias_dn,noise.prnu_fraction}) &&
        noise.electrons_per_dn>=1 && noise.electrons_per_dn<=10000 && noise.read_noise_e>=0 && noise.read_noise_e<=1000 &&
        noise.dark_current_e_per_s>=0 && noise.dark_current_e_per_s<=1e9 && noise.bias_dn>=0 && noise.bias_dn<=64 &&
        noise.prnu_fraction>=0 && noise.prnu_fraction<=.1, "invalid or excessive sensor noise parameters");
  Check(truth.optical_key.size()==64 && truth.optical_key.find_first_not_of("0123456789abcdef")==std::string::npos,
        "truth.optical_key must be 64 lowercase hex characters");
  Check(std::isfinite(truth.lens_k1) && truth.lens_k1>=0 && truth.lens_k1<=.05,
        "lens_k1 must be finite and in [0, 0.05] (pincushion model)");
  Check(Finite({tunnel_radius_m, tunnel_axis_z_m, tunnel_x_min_m, tunnel_x_max_m, rescale_max_period_s,
                pixel_pitch_m, fov_at_nominal_m, nominal_distance_m, exposure_s, trigger_delay_s,
                max_line_rate_hz, gate_start_rad, gate_end_rad, odo_gear_ratio, line_rate_hz,
                advance_per_rev_m, start_theta_rad, start_x_m, sample_period_s, debug_delay_per_batch_s}),
        "non-finite value");
  Check(tunnel_radius_m > 0 && tunnel_x_max_m > tunnel_x_min_m, "invalid tunnel");
  Check(scan_ppr > 0 && scan_edges_per_cycle > 0, "invalid scan encoder");
  Check(rescale_multiply > 0 && rescale_divide > 0 && rescale_max_period_s > 0, "invalid rescaler");
  Check(width > 1 && pixel_pitch_m > 0 && fov_at_nominal_m > 0 && nominal_distance_m > 0, "invalid camera");
  Check(exposure_s > 0 && trigger_delay_s >= 0 && max_line_rate_hz > 0, "invalid camera timing");
  Check(exposure_s < 1.0 / max_line_rate_hz, "exposure longer than the line period limit");
  Check(gate_end_rad > gate_start_rad && gate_end_rad - gate_start_rad < 2 * kPi, "invalid gate arc");
  Check(odo_ppr > 0 && odo_edges_per_cycle > 0 && odo_gear_ratio > 0, "invalid odometer");
  Check(line_rate_hz > 0 && advance_per_rev_m > 0 && sample_period_s > 0, "invalid motion");
  Check(profile.size() >= 2 && profile.front()[0] == 0, "profile must start at t=0 with at least two knots");
  for (size_t i = 0; i < profile.size(); ++i) {
    Check(std::isfinite(profile[i][0]) && std::isfinite(profile[i][1]) && profile[i][1] >= 0,
          "invalid profile knot");
    if (i) Check(profile[i][0] > profile[i - 1][0], "profile times must increase");
  }
  Check(truth.wheel_diameter_m > 0 && calibration.wheel_diameter_m > 0 && calibration.radius_m > 0,
        "invalid wheel or radius");
  const auto& m = truth.mount;
  Check(Finite({truth.scan_encoder_zero_rad, truth.gate_start_offset_rad, truth.gate_end_offset_rad,
                truth.head_mount_x_m, m.e_m, m.tangential_m, m.dy_m, m.dz_m, m.tilt_y_rad, m.tilt_z_rad,
                m.twist_rad, calibration.head_mount_x_m}),
        "non-finite truth or calibration");
  Check(batch_rows > 0 && batch_rows <= 16384, "render.batch_rows must be in [1, 16384]");
  if(contact_enabled)Check(Finite({odo_left_calibrated,odo_right_calibrated,odo_left_true,odo_right_true}) &&
    std::min({odo_left_calibrated,odo_right_calibrated,odo_left_true,odo_right_true})>0,"invalid dual odometer diameters");
  const auto& d=distance_stop;
  Check(Finite({d.target_m,d.ramp_s,d.brake_distance_m,d.tolerance_m,d.speed_tolerance_m_s,d.hold_s,d.timeout_s}) && d.target_m>=0,
        "invalid distance stop parameters");
  if(d.Enabled()) Check(contact_enabled && d.ramp_s>0 && d.brake_distance_m>0 &&
    d.brake_distance_m<d.target_m && d.tolerance_m>0 && d.tolerance_m<d.brake_distance_m &&
    d.speed_tolerance_m_s>0 && d.hold_s>0 && d.timeout_s>d.target_m/(advance_per_rev_m*NominalOmega()/(2*M_PI)),
    "distance stop requires contact mode and positive, consistent limits");
  Check(debug_column_stride >= 0 && debug_column_stride < width, "invalid debug column stride (0 disables)");
  Check(debug_delay_per_batch_s >= 0, "negative debug delay");
  Check(max_queued_batches > 0, "render.max_queued_batches must be positive");
  Check(block_rows > 0 && write_queue_bytes >= size_t(width) * block_rows, "write queue smaller than a block");
}

double Config::PixelTangent(double u) const {
  const double qd=(u-.5*(width-1))/(.5*width);
  double qu=qd;
  for(int i=0;i<6;++i)
    qu-=(qu*(1+truth.lens_k1*qu*qu)-qd)/(1+3*truth.lens_k1*qu*qu);
  return qu*(.5*width)*pixel_pitch_m/FocalLength();
}
double Config::PixelTangentStep(double u, PixelDirection direction) const {
  const double qu=PixelTangent(u)*FocalLength()/(.5*width*pixel_pitch_m);
  return pixel_pitch_m/FocalLength()/(1+(direction==PixelDirection::AlongLine?3:1)*truth.lens_k1*qu*qu);
}

double Config::NominalOmega() const { return 2 * kPi * line_rate_hz / RowsPerRev(); }

std::string Config::OpticalSignature() const {
  const auto& m=truth.mount;
  nlohmann::json key={{"model","ssb.optics.v2"},{"width",width},{"pitch",pixel_pitch_m},
    {"fov",fov_at_nominal_m},{"distance",nominal_distance_m},{"exposure",exposure_s},
    {"lens",truth.lens_k1},{"mount",{m.e_m,m.tangential_m,m.dy_m,m.dz_m,m.tilt_y_rad,m.tilt_z_rad,m.twist_rad}}};
  key["assembly"]={base_reference_z_m,scan_axis_height_m};
  if(!optical_scene.empty()) {
    std::ifstream in(optical_scene);nlohmann::json scene;in>>scene;
    key["lamp"]=scene.at("lamp");key["response_gain"]=scene.at("response_gain");
    key["indirect_fill"]=scene.value("indirect_fill_relative",0.);
    if (scene.contains("curve_frames")) key["curve_frames"] = scene.at("curve_frames");
  }
  if (truth.sensor_noise.enabled) {
    auto sensor = TruthJson().at("sensor_noise");
    sensor.erase("realization_seed"); // a new temporal realization does not change the optical rig
    key["sensor_response"] = sensor;
  }
  return HmacSha256Hex(truth.optical_key, key.dump());
}

nlohmann::json Config::ObservableJson() const {
  nlohmann::json j;
  j["schema"] = "ssb.observable_config.v1";
  j["robot"]={{"base_reference_z_m",base_reference_z_m},{"scan_axis_height_m",scan_axis_height_m}};
  j["tunnel"] = {{"x_min_m", tunnel_x_min_m}, {"x_max_m", tunnel_x_max_m}};
  j["scan_encoder"] = {{"ppr", scan_ppr}, {"edges_per_cycle", scan_edges_per_cycle}};
  j["rescaler"] = {{"multiply", rescale_multiply}, {"divide", rescale_divide},
                   {"max_period_s", rescale_max_period_s}};
  j["camera"] = {{"width", width}, {"pixel_pitch_m", pixel_pitch_m}, {"fov_at_nominal_m", fov_at_nominal_m},
                 {"nominal_distance_m", nominal_distance_m}, {"exposure_s", exposure_s},
                 {"trigger_delay_s", trigger_delay_s}, {"max_line_rate_hz", max_line_rate_hz},
                 {"focal_length_m", FocalLength()}, {"optical_signature", OpticalSignature()}};
  j["camera"]["sensor_noise_enabled"] = truth.sensor_noise.enabled;
  j["gate"] = {{"start_rad", gate_start_rad}, {"end_rad", gate_end_rad}};
  j["odometer"] = {{"ppr", odo_ppr}, {"edges_per_cycle", odo_edges_per_cycle}, {"gear_ratio", odo_gear_ratio}};
  j["motion"] = {{"line_rate_hz", line_rate_hz}, {"advance_per_rev_m", advance_per_rev_m},
                 {"start_x_m", start_x_m}, {"sample_period_s", sample_period_s}, {"profile", profile}};
  if(distance_stop.Enabled()) {
    const auto& d=distance_stop;
    j["motion"]["distance_stop"]={{"target_m",d.target_m},{"ramp_s",d.ramp_s},
      {"brake_distance_m",d.brake_distance_m},{"tolerance_m",d.tolerance_m},
      {"speed_tolerance_m_s",d.speed_tolerance_m_s},{"hold_s",d.hold_s},{"timeout_s",d.timeout_s}};
  }
  j["calibration"] = {{"wheel_diameter_m", calibration.wheel_diameter_m}, {"radius_m", calibration.radius_m},
                      {"head_mount_x_m", calibration.head_mount_x_m}};
  j["render"] = {{"batch_rows", batch_rows}, {"debug_column_stride", debug_column_stride},
                 {"max_queued_batches", max_queued_batches}};
  j["storage"] = {{"block_rows", block_rows}};
  if (!mission.is_null()) j["mission"] = mission;
  if (!inspection.is_null()) j["inspection"] = inspection;
  j["derived"] = {{"counts_per_rev", CountsPerRev()}, {"rows_per_rev", RowsPerRev()}};
  if(contact_enabled){j["contact"]={{"enabled",true},{"layout","front-drive/measuring-wheel-encoders"}};
    j["calibration"]["odo_left_diameter_m"]=odo_left_calibrated;j["calibration"]["odo_right_diameter_m"]=odo_right_calibrated;}
  return j;
}

nlohmann::json Config::TruthJson() const {
  const auto& m = truth.mount;
  nlohmann::json j={{"schema", "ssb.truth.v1"},
          {"tunnel", {{"radius_m", tunnel_radius_m}, {"axis_z_m", tunnel_axis_z_m}}},
          {"start_theta_rad", start_theta_rad},
          {"wheel_diameter_m", truth.wheel_diameter_m},
          {"lens_k1", truth.lens_k1},
          {"optical_key", truth.optical_key},
          {"robot",{{"base_reference_z_m",base_reference_z_m},{"scan_axis_height_m",scan_axis_height_m}}},
          {"scan_encoder_zero_rad", truth.scan_encoder_zero_rad},
          {"gate_start_offset_rad", truth.gate_start_offset_rad},
          {"gate_end_offset_rad", truth.gate_end_offset_rad},
          {"head_mount_x_m", truth.head_mount_x_m},
          {"mount",
           {{"e_m", m.e_m}, {"tangential_m", m.tangential_m}, {"dy_m", m.dy_m}, {"dz_m", m.dz_m},
            {"tilt_y_rad", m.tilt_y_rad}, {"tilt_z_rad", m.tilt_z_rad}, {"twist_rad", m.twist_rad}}},
          {"config_sha256", source_sha256}};
  const auto& noise = truth.sensor_noise;
  j["sensor_noise"]={{"model","shot_read_prnu_v1"},{"enabled",noise.enabled},
    {"pattern_seed",noise.pattern_seed},{"realization_seed",noise.realization_seed},
    {"electrons_per_dn",noise.electrons_per_dn},{"read_noise_e",noise.read_noise_e},
    {"dark_current_e_per_s",noise.dark_current_e_per_s},{"bias_dn",noise.bias_dn},{"prnu_fraction",noise.prnu_fraction}};
  if(contact_enabled){j["odo_left_diameter_m"]=odo_left_true;j["odo_right_diameter_m"]=odo_right_true;}
  return j;
}

ProfileState EvaluateProfile(const std::vector<std::array<double, 2>>& k, double t) {
  if (k.empty() || t < k.front()[0]) throw std::invalid_argument("profile evaluated before its start");
  double integral = 0;
  for (size_t i = 0; i + 1 < k.size(); ++i) {
    const double ta = k[i][0], tb = k[i + 1][0], fa = k[i][1], fb = k[i + 1][1], H = tb - ta;
    if (t >= tb) {
      integral += H * 0.5 * (fa + fb);
      continue;
    }
    const double u = (t - ta) / H, u3 = u * u * u;
    const double S = u3 * (10 + u * (-15 + 6 * u));
    const double I = u3 * u * (2.5 + u * (-3 + u));  // integral of S from 0 to u
    return {fa + (fb - fa) * S, integral + H * (fa * u + (fb - fa) * I)};
  }
  return {k.back()[1], integral + (t - k.back()[0]) * k.back()[1]};
}

}  // namespace ssb

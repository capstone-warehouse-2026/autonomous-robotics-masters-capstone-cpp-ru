#include <karto_sdk/Mapper.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

struct LoopListener : karto::MapperLoopClosureListener {
  unsigned count=0;
  void EndLoopClosure(const std::string &) override { ++count; }
};

int main(int argc, char ** argv) {
  if (argc != 5) { std::cerr << "replay PREFIX.posegraph PREFIX.data baseline|candidate OUTPUT_PREFIX\n"; return 2; }
  const auto start=std::chrono::steady_clock::now();
  rclcpp::init(argc,argv);
  const std::string mode=argv[3], prefix=argv[4];
  if (mode!="baseline" && mode!="candidate") throw std::invalid_argument("Expected baseline or candidate");
  karto::Dataset source_data;
  source_data.LoadFromFile(argv[2]);
  for (auto object:source_data.GetLasers()) {
    auto sensor=dynamic_cast<karto::Sensor *>(object);
    if (sensor) karto::SensorManager::GetInstance()->RegisterSensor(sensor,true);
  }
  karto::Mapper source_mapper;
  source_mapper.LoadFromFile(argv[1]);
  auto scans=source_mapper.GetAllProcessedScans();
  std::stable_sort(scans.begin(),scans.end(),[](auto a,auto b){return a->GetTime()<b->GetTime();});
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides({rclcpp::Parameter("use_sim_time",true),rclcpp::Parameter("debug_logging",false),
    rclcpp::Parameter("ceres_linear_solver","SPARSE_NORMAL_CHOLESKY"),rclcpp::Parameter("ceres_preconditioner","SCHUR_JACOBI"),
    rclcpp::Parameter("ceres_trust_strategy","LEVENBERG_MARQUARDT"),rclcpp::Parameter("ceres_dogleg_type","TRADITIONAL_DOGLEG"),
    rclcpp::Parameter("ceres_loss_function","None"),rclcpp::Parameter("mode","mapping")});
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("g1_selected_scan_replay",options);
  pluginlib::ClassLoader<karto::ScanSolver> loader("slam_toolbox","karto::ScanSolver");
  auto solver=loader.createSharedInstance("solver_plugins::CeresSolver");
  solver->Configure(node);
  std::vector<std::unique_ptr<karto::LocalizedRangeScan>> retained;
  karto::Mapper mapper;
  for (auto parameter:source_mapper.GetParameters()) {
    auto target=mapper.GetParameter(parameter->GetName());
    if (target) target->SetValueFromString(parameter->GetValueAsString());
  }
  const std::vector<std::pair<std::string,std::string>> settings={
    {"LoopSearchMaximumDistance","1.0"},{"LoopSearchSpaceDimension","2.0"},
    // Вызов ROS setParamLoopMatchMaximumVarianceCoarse(.5) сохраняет Square(.5)=.25.
    {"LoopMatchMinimumChainSize","10"},{"LoopMatchMaximumVarianceCoarse","0.25"},
    {"LoopMatchMinimumResponseCoarse","0.7"},{"LoopMatchMinimumResponseFine","0.8"}};
  if (mode=="candidate") for(const auto & setting:settings) {
    auto parameter=mapper.GetParameter(setting.first);
    if (!parameter) throw std::runtime_error("Missing parameter "+setting.first);
    parameter->SetValueFromString(setting.second);
  }
  mapper.SetScanSolver(solver.get());
  LoopListener listener;
  mapper.AddListener(&listener);
  std::ofstream params(prefix+"-parameters.txt");
  for(auto p:mapper.GetParameters()) params<<p->GetName()<<'='<<p->GetValueAsString()<<'\n';
  std::ofstream trace(prefix+"-trace.csv");
  trace<<"input_index,source_unique_id,source_stamp_s,accepted,loop_count,odom_x,odom_y,corrected_x,corrected_y\n"<<std::setprecision(12);
  unsigned accepted=0;
  for(std::size_t i=0;i<scans.size();++i) {
    auto original=scans[i];
    auto fresh=std::make_unique<karto::LocalizedRangeScan>(original->GetSensorName(),original->GetRangeReadingsVector());
    fresh->SetTime(original->GetTime());
    fresh->SetOdometricPose(original->GetOdometricPose());
    fresh->SetCorrectedPose(original->GetOdometricPose());
    const bool used=mapper.Process(fresh.get());
    accepted+=used;
    const auto a=fresh->GetOdometricPose(),b=fresh->GetCorrectedPose();
    trace<<i<<','<<original->GetUniqueId()<<','<<original->GetTime()<<','<<used<<','<<listener.count<<','<<a.GetX()<<','<<a.GetY()<<','<<b.GetX()<<','<<b.GetY()<<'\n';
    if(used) retained.push_back(std::move(fresh));
    if(i%100==0) std::cout<<mode<<" processed="<<i<<" accepted="<<accepted<<" offline_loops="<<listener.count<<std::endl;
  }
  const auto processed=mapper.GetAllProcessedScans();
  std::unique_ptr<karto::OccupancyGrid> grid(karto::OccupancyGrid::CreateFromScans(processed,.05,2,.1));
  if(!grid) return 3;
  const auto offset=grid->GetCoordinateConverter()->GetOffset();
  std::ofstream pgm(prefix+".pgm",std::ios::binary);
  pgm<<"P5\n"<<grid->GetWidth()<<' '<<grid->GetHeight()<<"\n255\n";
  for(int y=grid->GetHeight()-1;y>=0;--y) for(int x=0;x<grid->GetWidth();++x) {
    auto value=grid->GetValue(karto::Vector2<kt_int32s>(x,y));
    unsigned char pixel=value==karto::GridStates_Occupied?0:value==karto::GridStates_Free?254:205;
    pgm.write(reinterpret_cast<const char *>(&pixel),1);
  }
  const auto basename=prefix.substr(prefix.find_last_of('/')+1);
  std::ofstream yaml(prefix+".yaml");
  yaml<<std::setprecision(15)<<"image: "<<basename<<".pgm\nmode: trinary\nresolution: 0.05\norigin: ["<<offset.GetX()<<", "<<offset.GetY()<<", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  mapper.RemoveListener(&listener);
  mapper.SaveToFile(prefix+".posegraph");
  const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  std::ofstream result(prefix+"-summary.json");
  result<<"{\"evidence_kind\":\"OFFLINE graph-derived selected-scan replay, not raw sensor bag or live loop proof\",\"mode\":\""<<mode<<"\",\"input_scans\":"<<scans.size()<<",\"accepted_scans\":"<<accepted<<",\"offline_loop_events\":"<<listener.count<<",\"wall_seconds\":"<<elapsed<<"}\n";
  std::cout<<"DONE "<<mode<<" seconds="<<elapsed<<" offline_events="<<listener.count<<std::endl;
  rclcpp::shutdown();
}

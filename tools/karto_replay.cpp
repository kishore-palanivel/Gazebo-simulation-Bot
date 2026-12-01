// Offline diagnostic only: installed Karto scan matcher/graph with a small
// standalone Ceres SE(2) solver, without ROS nodes, DDS or simulator truth input.
#include <karto_sdk/Mapper.h>
#include <ceres/ceres.h>
#include <Eigen/Cholesky>
#include <array>
#include <fstream>
#include <map>
#include <sstream>

struct Constraint {
  int a,b;
  Eigen::Vector3d measurement;
  Eigen::Matrix3d whitening;
  template<class T> bool operator()(const T* const x,const T* const y,T* r) const {
    using std::sin;using std::cos;using std::atan2;
    T c=cos(x[2]),s=sin(x[2]);
    T error[3]={c*(y[0]-x[0])+s*(y[1]-x[1])-T(measurement[0]),
      -s*(y[0]-x[0])+c*(y[1]-x[1])-T(measurement[1]),
      atan2(sin(y[2]-x[2]-T(measurement[2])),cos(y[2]-x[2]-T(measurement[2])))};
    for(int i=0;i<3;++i){r[i]=T(0);for(int j=0;j<3;++j)r[i]+=T(whitening(i,j))*error[j];}
    return true;
  }
};

class OfflineSolver:public karto::ScanSolver {
 public:
  std::map<int,std::array<double,3>> nodes;
  std::vector<Constraint> edges;
  IdPoseVector corrections;
  int solves=0;
  void Configure(rclcpp::Node::SharedPtr) override {}
  void AddNode(karto::Vertex<karto::LocalizedRangeScan>* vertex) override {
    auto scan=vertex->GetObject();auto p=scan->GetCorrectedPose();
    nodes.emplace(scan->GetUniqueId(),std::array<double,3>{p.GetX(),p.GetY(),p.GetHeading()});
  }
  void AddConstraint(karto::Edge<karto::LocalizedRangeScan>* edge) override {
    auto info=static_cast<karto::LinkInfo*>(edge->GetLabel());auto p=info->GetPoseDifference();
    auto c=info->GetCovariance();Eigen::Matrix3d covariance;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)covariance(i,j)=c(i,j);
    covariance.diagonal().array()+=1e-9;
    Eigen::Matrix3d whitening=covariance.inverse().llt().matrixL().transpose();
    edges.push_back({edge->GetSource()->GetObject()->GetUniqueId(),
      edge->GetTarget()->GetObject()->GetUniqueId(),Eigen::Vector3d(p.GetX(),p.GetY(),p.GetHeading()),whitening});
  }
  void Compute() override {
    ceres::Problem problem;
    for(auto& edge:edges)problem.AddResidualBlock(
      new ceres::AutoDiffCostFunction<Constraint,3,3,3>(new Constraint(edge)),
      new ceres::HuberLoss(.7),nodes.at(edge.a).data(),nodes.at(edge.b).data());
    if(nodes.empty()||edges.empty())return;
    problem.SetParameterBlockConstant(nodes.begin()->second.data());
    ceres::Solver::Options options;options.linear_solver_type=ceres::SPARSE_NORMAL_CHOLESKY;
    options.max_num_iterations=40;options.num_threads=1;
    ceres::Solver::Summary summary;ceres::Solve(options,&problem,&summary);
    if(!summary.IsSolutionUsable())throw std::runtime_error("Offline graph optimization failed");
    corrections.clear();
    for(auto& item:nodes)corrections.emplace_back(item.first,karto::Pose2(item.second[0],item.second[1],item.second[2]));
    ++solves;
  }
  const IdPoseVector& GetCorrections()const override{return corrections;}
  void Clear()override{corrections.clear();}
};

int main(int argc,char** argv){
  if(argc!=4){std::cerr<<"usage: karto_replay parameters scans output\n";return 2;}
  karto::Dataset dataset;OfflineSolver solver;karto::Mapper mapper;mapper.SetScanSolver(&solver);
  std::ifstream parameters(argv[1]);std::string key,value;double time_gate=0.;
  while(parameters>>key>>value){
    if(key=="RosMinimumTimeInterval"){time_gate=std::stod(value);continue;}
    auto parameter=mapper.GetParameter(key);
    if(!parameter)throw std::runtime_error("Unknown Karto parameter: "+key);
    parameter->SetValueFromString(value);
  }
  auto laser=karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom,karto::Name("diagnostic_laser"));
  laser->SetMinimumRange(.12);laser->SetMaximumRange(12.);laser->SetRangeThreshold(12.);
  laser->SetMinimumAngle(-karto::KT_PI);laser->SetMaximumAngle(karto::KT_PI);laser->SetAngularResolution(2*karto::KT_PI/359.);
  dataset.Add(laser);
  std::ifstream input(argv[2]);std::ofstream output(argv[3]);
  std::string line;int index=0;double last_input=-1e9;
  while(std::getline(input,line)){
    std::istringstream row(line);double t,x,y,yaw,d;if(!(row>>t>>x>>y>>yaw))continue;
    if(t-last_input<time_gate-1e-8){++index;continue;}
    last_input=t;
    karto::RangeReadingsVector ranges;while(row>>d)ranges.push_back(d);
    if(ranges.size()!=360)throw std::runtime_error("Expected 360 ranges");
    auto scan=new karto::LocalizedRangeScan(laser->GetName(),ranges);
    scan->SetTime(t);scan->SetOdometricPose(karto::Pose2(x,y,yaw));scan->SetCorrectedPose(karto::Pose2(x,y,yaw));
    if(mapper.Process(scan)){
      dataset.Add(scan);auto p=scan->GetCorrectedPose();
      output<<index<<","<<p.GetX()<<","<<p.GetY()<<","<<p.GetHeading()<<","<<solver.solves<<"\n";
    }else delete scan;
    ++index;
  }
  output.close();std::ofstream poses(std::string(argv[3])+".poses");
  for(auto scan:mapper.GetAllProcessedScans()){
    auto p=scan->GetCorrectedPose();poses<<scan->GetTime()<<","<<p.GetX()<<","<<p.GetY()<<","<<p.GetHeading()<<"\n";
  }
  std::cout<<"Processed "<<mapper.GetAllProcessedScans().size()<<" scans; graph optimizations "<<solver.solves<<"\n";
}

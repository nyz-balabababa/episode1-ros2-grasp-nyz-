#include "../src/execution.hpp"
#include "../src/task_goal.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <cmath>
#include <stdexcept>
using J=nlohmann::json;
int main(int argc,char**argv) {
 try {
  using episode_vla::task_target_color;
  if(task_target_color("Pick up the blue cube and hold it above the table.","auto")!="blue" ||
     task_target_color("Pick up the red cube and hold it above the table.","auto")!="red" ||
     task_target_color("Grasp the BLUE block.","auto")!="blue" ||
     task_target_color("Pick up the blue cube.","red")!="red")
    throw std::runtime_error("Task evaluation target selection failed");
  J cases;std::ifstream(argv[1])>>cases;
  for(const auto& c:cases) {
   episode_vla::Simulation sim(c.at("scene"));
   if(c.value("verify_dual_reset",false)) {
    for(int seed=0;seed<64;++seed) {
     sim.reset(seed,{});
     auto red=J::parse(sim.diagnostics())["object"];
     sim.set_evaluation_target("blue");
     auto blue=J::parse(sim.diagnostics())["object"];
     if(std::abs(double(red[0])-double(blue[0]))<.03-1e-6 &&
        std::abs(double(red[1])-double(blue[1]))<.03-1e-6)
      throw std::runtime_error("Random reset left overlapping cubes");
    }
    bool rejected=false;
    try {sim.reset(1,{.24,0.},{.24,0.});}
    catch(const std::invalid_argument&){rejected=true;}
    if(!rejected)throw std::runtime_error("Explicit overlapping positions were accepted");
   }
   sim.reset(c.at("seed"),c.at("xy"),c.value("blue_xy",std::vector<double>{}));
   if(c.contains("evaluation_color")) {
    const auto before=sim.state();
    sim.set_evaluation_target(c.at("evaluation_color"));
    if(before!=sim.state())throw std::runtime_error("Evaluation target changed robot state");
   }
   if(argc>2) {
    for(int camera=0;camera<2;++camera) {
     auto pixels=sim.image(camera);
     auto name=std::string(argv[2])+"/"+c.at("id").get<std::string>()+"_"+std::to_string(camera)+".rgb";
     std::ofstream f(name,std::ios::binary);
     f.write(reinterpret_cast<const char*>(pixels.data()),pixels.size());
    }
   }
   auto d=J::parse(sim.diagnostics());
   double expected=double(c.at("support_m"))+.015;
   if(std::abs(double(d["object"][2])-expected)>1e-9 || sim.success())
    throw std::runtime_error("Incorrect reset height or stale success");
   for(const auto& a:c.at("actions"))sim.step(a.get<episode_vla::Action>());
   if(!sim.success())throw std::runtime_error("C++ did not reproduce expert lift");
   if(c.value("verify_wrong_target",false)) {
    sim.set_evaluation_target("red");
    for(int tick=0;tick<episode_vla::fps;++tick)sim.hold();
    if(sim.success())throw std::runtime_error("Holding blue was credited to red");
   }
   sim.reset(c.at("seed"),c.at("xy"));
   if(sim.success())throw std::runtime_error("Reset retained old success");
   std::cout<<J({{"support_m",c.at("support_m")},{"expert_success",true}})<<std::endl;
  }
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}

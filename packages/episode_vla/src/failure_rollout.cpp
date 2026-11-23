// Opt-in experiment: production C++ Controller/Simulation, no expert fallback.
#include "execution.hpp"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <cmath>
using namespace episode_vla;
using J=nlohmann::json;
int main(int argc,char **argv) {
  if(argc!=7) {std::cerr<<"scene url scenarios output capture(0/1) seconds\\n";return 1;}
  try {
    J scenarios; std::ifstream(argv[3])>>scenarios;
    std::filesystem::path root=argv[4];
    if(!std::filesystem::create_directory(root)) throw std::runtime_error("Output already exists");
    J results=J::array();
    for(const auto & scene:scenarios) {
      auto dir=root/scene.at("id").get<std::string>();std::filesystem::create_directory(dir);
      Simulation sim(scene.value("scene", std::string(argv[1])));
      if (scene.value("native_goal_target", false)) {
        const auto & layout = scene.at("layout_xy");
        sim.reset(scene.at("seed"), layout.at("red").get<std::vector<double>>(),
          layout.at("blue").get<std::vector<double>>());
        sim.set_evaluation_target(scene.at("target_color").get<std::string>());
      } else {
        // Preserve historical benchmark fixtures for reproducible comparisons.
        sim.reset(scene.at("seed"), scene.at("xy").get<std::vector<double>>());
      }
      Controller controller(argv[2],sim.lower(),sim.upper(),scene.value("feedback_prefix_match",false),scene.value("serial_grip_join",false));
      sim.image(0);sim.image(1);
      std::ofstream trace;
      if (!scene.value("compact", false)) trace.open(dir/"trace.jsonl");
      controller.start(scene.value("instruction", std::string("Pick up the red cube and hold it above the table.")));
      const auto begin=Clock::now(); auto next=begin;
      std::shared_ptr<const Snapshot> snapshot;
      bool captured=false,closing=false,triggered=false,recovered=false,empty=false;
      int sustained=0; double best=1e9,preclose=-1.;std::uint64_t seq=0;
      J first_trigger=nullptr;
      while(std::chrono::duration<double>(Clock::now()-begin).count()<std::stod(argv[6])) {
        auto now=Clock::now();
        if(std::chrono::duration<double>(now-next).count()>.25) controller.fault("Experiment servo deadline missed");
        auto state=sim.state();
        if(!snapshot || now-snapshot->captured>=std::chrono::milliseconds(100)) {
          snapshot=std::make_shared<const Snapshot>(Snapshot{seq,now,state,{sim.image(0),sim.image(1)},sim.commanded()});
        }
        auto action=controller.tick(snapshot,state,sim.commanded());
        auto d=J::parse(sim.diagnostics());
        double error=d["xy_error_m"],opening=d["opening"],z=d["tcp"][2],objz=d["object"][2];
        best=std::min(best,error);
        // First round: an open, low, off-center hand after meaningful model motion.
        bool eligible=seq>=30 && !closing && opening>.75 && double(d["commanded_opening"])>.75 &&
          error>.022 && error<.13 && z<.11 && z>.025 && objz<.04 &&
          !bool(d["left_contact"]) && !bool(d["right_contact"]);
        sustained=eligible?sustained+1:0;
        if(sustained>=3 && !triggered) {
          triggered=true;first_trigger=d;first_trigger["tick"]=seq;
          first_trigger["wall_s"]=std::chrono::duration<double>(now-begin).count();
          if(std::string(argv[5])=="1") {
            J save=J::parse(sim.checkpoint());save["scene"]=scene;save["trigger"]=first_trigger;
            save["source"]="actual_model_deviation";save["expert_used_before_capture"]=false;
            std::ofstream(dir/"takeover.json")<<save.dump(2);captured=true;
          }
        }
        if(triggered && !closing && error<=.015 && opening>.65) recovered=true;
        if(!closing && action && (*action)[6]<.65) {closing=true;preclose=error;}
        if(closing && opening<.25 && !bool(d["left_contact"]) && !bool(d["right_contact"]) &&
          objz<.04 && z>.06) empty=true;
        d["tick"]=seq;d["wall_s"]=std::chrono::duration<double>(now-begin).count();
        d["state"]=controller.state();d["action"]=action?J(*action):J(nullptr);
        d["commanded"]=sim.commanded();d["joints"]=state;
        if (trace.is_open()) trace<<d.dump()<<"\n";
        if(captured) break; // Restore later in a separate expert-only process.
        if(action) sim.step(*action);else sim.hold();
        if(sim.success()) {controller.finish();break;}
        if(controller.state()=="FAULT") break;
        ++seq;next=begin+std::chrono::nanoseconds((seq*1000000000ULL)/fps);
        std::this_thread::sleep_until(next);
      }
      J result{{"scene",scene},{"captured",captured},{"triggered",triggered},
        {"trigger",first_trigger},{"recovered_before_close",recovered},{"empty_grasp",empty},
        {"preclose_xy_error_m",preclose<0?J(nullptr):J(preclose)},{"best_xy_error_m",best},
        {"success",sim.success()},{"state",controller.state()},{"detail",controller.detail()},
        {"elapsed_s",std::chrono::duration<double>(Clock::now()-begin).count()},
        {"expert_fallback",false},{"metrics",{{"accepted_chunks",controller.metrics().accepted_chunks},
         {"last_inference_s",controller.metrics().last_inference_s},
         {"hold_ticks",controller.metrics().hold_ticks},
         {"expired_chunks",controller.metrics().expired_chunks},
         {"rejected_chunks",controller.metrics().rejected_chunks},
         {"admission_rejections",controller.metrics().admission_rejections},
         {"serial_join_chunks",controller.metrics().serial_join_chunks},{"replans",controller.metrics().replans},
         {"recoveries",controller.metrics().recoveries},{"max_action_gap_s",controller.metrics().max_action_gap_s},
         {"buffer_expirations",controller.metrics().buffer_expirations},{"playback_stalls",controller.metrics().playback_stalls}}}};
      controller.cancel();
      std::ofstream(dir/"result.json")<<result.dump(2);results.push_back(result);
      std::ofstream(root/"summary.json")<<results.dump(2);
      std::cout<<result.dump()<<std::endl;
    }
  } catch(const std::exception &e) {std::cerr<<e.what()<<std::endl;return 1;}
}

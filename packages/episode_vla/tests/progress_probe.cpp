#include "chunk_progress.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
using namespace episode_vla;
using J=nlohmann::json;
int main() {
  J events; std::cin >> events;
  ChunkProgress p; J results=J::array();
  for (const auto & e:events) {
    J out;
    std::string op=e.at("op");
    if(op=="mode") {p.feedback_prefix_match=e.value("feedback_prefix_match",false);
      p.serial_grip_join=e.value("serial_grip_join",false);}
    else if(op=="observe") {p.observe(e.at("measured").get<Action>(),e.at("commanded").get<Action>());}
    else if(op=="replace") {
      auto result=p.replace(e.at("actions").get<Chunk>(),e.at("captured"),e.at("now"),
        e.at("origin").get<Action>(),e.at("request_command").get<Action>(),e.at("revision"));
      out["admission"]=result==ChunkProgress::Admission::accepted ? "accepted" :
        result==ChunkProgress::Admission::expired ? "expired" : "rejected";
    } else if(op=="sample") {
      auto a=p.sample(e.at("now").get<double>());
      out["action"]=a ? J(*a) : J(nullptr);
    } else if(op=="reset") {p.reset();}
    out["revision"]=p.revision; out["phase"]=p.phase; out["replan"]=p.replan;
    out["slowed"]=p.slowed; out["tracking_error"]=p.tracking_error; out["limit_gap"]=p.limit_gap;
    results.push_back(out);
  }
  std::cout << results.dump() << std::endl;
}

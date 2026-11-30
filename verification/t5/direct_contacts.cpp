// Evaluator-only Gazebo Classic SystemPlugin. It never publishes robot inputs.
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <stdexcept>
#include <string>

namespace gazebo {
namespace {
std::string Env(const char *name, const char *fallback) {
  const char *value = std::getenv(name);
  return value && *value ? value : fallback;
}
std::string Json(const std::string &value) {
  std::string result = "\"";
  for (unsigned char c : value) {
    if (c == '\\' || c == '"') result += '\\';
    if (c < 32) throw std::runtime_error("Control character in collision name");
    result += c;
  }
  return result + "\"";
}
bool Robot(const std::string &name) { return name.rfind("go1::", 0) == 0; }
bool Floor(const std::string &name) {
  return name.rfind("floor::", 0) == 0 || name.rfind("ground_plane::", 0) == 0;
}
bool Foot(const std::string &name) {
  for (const char *leg : {"FR", "FL", "RR", "RL"})
    if (name.rfind(std::string("go1::") + leg + "_foot::", 0) == 0) return true;
  return false;
}
std::string Kind(const std::string &a, const std::string &b) {
  if (!Robot(a) && !Robot(b)) return "nonrobot";
  if (Robot(a) && Robot(b)) return "self";
  if ((Foot(a) && Floor(b)) || (Foot(b) && Floor(a))) return "feet_floor";
  return "forbidden";
}
}  // namespace

class DirectContacts final : public SystemPlugin {
 public:
  void Load(int, char **) override {
    directory = Env("GO1_DIRECT_CONTACTS_DIR", "/tmp/direct-contacts");
    expectedWorld = Env("GO1_DIRECT_CONTACTS_WORLD", "course_w10");
    std::filesystem::create_directories(directory);
    for (const char *file : {"raw.jsonl", "all-points.csv", "status.jsonl", "STOP"})
      if (std::filesystem::exists(directory + "/" + file))
        throw std::runtime_error("Refusing to overwrite direct contact evidence: " + directory);
    raw.open(directory + "/raw.jsonl");
    points.open(directory + "/all-points.csv");
    status.open(directory + "/status.jsonl");
    if (!raw || !points || !status) throw std::runtime_error("Cannot create contact evidence");
    raw << std::setprecision(12);
    points << std::setprecision(12);
    status << std::setprecision(12);
    points << "frame,time_s,contact_time_s,contact_index,point_index,collision1,collision2,kind,"
              "body1_fx_n,body1_fy_n,body1_fz_n,body1_norm_n,body2_fx_n,body2_fy_n,body2_fz_n\n";
    begin = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DirectContacts::OnBegin, this, std::placeholders::_1));
    end = event::Events::ConnectWorldUpdateEnd(std::bind(&DirectContacts::OnEnd, this));
    gzmsg << "Evaluator direct contacts enabled; evidence directory " << directory << "\n";
  }

  ~DirectContacts() override {
    end.reset();
    begin.reset();
    if (!finished && frames) Finish("plugin_unload");
  }

 private:
  void OnBegin(const common::UpdateInfo &info) {
    relevantUpdate = false;
    if (finished || info.worldName != expectedWorld) return;
    relevantUpdate = true;
    if (world) return;
    world = physics::get_world(expectedWorld);
    if (!world || !world->Physics()) throw std::runtime_error("Missing evaluator world physics");
    manager = world->Physics()->GetContactManager();
    if (!manager) throw std::runtime_error("Missing evaluator contact manager");
    originalNeverDrop = manager->NeverDropContacts();
    // This requests ODE contact feedback allocation even without subscribers.
    // It does not change collision detection, contact joints, surfaces or forces.
    manager->SetNeverDropContacts(true);
    step = world->Physics()->GetMaxStepSize();
    if (!std::isfinite(step) || step <= 0) throw std::runtime_error("Invalid physics step");
    status << "{\"type\":\"configuration\",\"source\":\"ContactManager at WorldUpdateEnd\","
           << "\"world\":" << Json(expectedWorld)
           << ",\"physics_engine\":" << Json(world->Physics()->GetType())
           << ",\"physics_step_s\":" << step
           << ",\"never_drop_before\":" << (originalNeverDrop ? "true" : "false")
           << ",\"never_drop_after\":true,\"force_rule\":\"sum of body1 point norms per unordered pair, once\"}\n";
    status.flush();
  }

  void OnEnd() {
    if (finished || !relevantUpdate || !manager) return;
    const double now = world->SimTime().Double();
    if (frames && now <= lastTime + 1e-12) {
      ++nonIncreasingUpdates;
      return;
    }
    if (!world->PhysicsEnabled() || !manager->NeverDropContacts()) ++readErrors;
    if (!frames) {
      firstTime = now;
      status << "{\"type\":\"ready\",\"time_s\":" << now << "}\n";
      const auto readyFile = Env("GO1_DIRECT_CONTACTS_READY_FILE", "");
      if (!readyFile.empty()) {
        std::ofstream ready(readyFile);
        if (!ready) throw std::runtime_error("Cannot write evaluator ready file");
        ready << std::setprecision(12) << "{\"type\":\"ready\",\"time_s\":" << now << "}\n";
      }
    } else {
      maxGap = std::max(maxGap, now - lastTime);
      if (now - lastTime > step * 1.5) {
        ++gaps;
        active.clear();
        recorded.clear();
      }
    }
    ++frames;
    lastTime = now;
    const auto count = manager->GetContactCount();
    if (!count) ++emptyFrames;
    std::map<std::string, double> forbidden;
    double ctMin = -1, ctMax = -1;
    raw << "{\"t\":" << now << ",\"a\":" << frames << ",\"f\":[";
    bool first = true;
    for (unsigned int i = 0; i < count; ++i) {
      const auto *contact = manager->GetContact(i);
      if (!contact || !contact->collision1 || !contact->collision2 || contact->count < 0 ||
          contact->count > MAX_CONTACT_JOINTS) { ++readErrors; continue; }
      if (!contact->count) continue;  // Same valid-contact rule as PublishContacts.
      const auto a = contact->collision1->GetScopedName();
      const auto b = contact->collision2->GetScopedName();
      const auto kind = Kind(a, b);
      const double stamp = contact->time.Double();
      double force = 0;
      for (int j = 0; j < contact->count; ++j) {
        const auto &f = contact->wrench[j].body1Force;
        const auto &f2 = contact->wrench[j].body2Force;
        const double norm = f.Length();
        if (!std::isfinite(norm)) ++readErrors;
        force += norm;
        points << frames << ',' << now << ',' << stamp << ',' << i << ',' << j << ','
               << Json(a) << ',' << Json(b) << ',' << kind << ','
               << f.X() << ',' << f.Y() << ',' << f.Z() << ',' << norm << ','
               << f2.X() << ',' << f2.Y() << ',' << f2.Z() << '\n';
        ++pointRows;
      }
      if (kind == "nonrobot") continue;
      ++robotContacts;
      ctMin = ctMin < 0 ? stamp : std::min(ctMin, stamp);
      ctMax = std::max(ctMax, stamp);
      maxObservedForce = std::max(maxObservedForce, force);
      observedPairs.insert(std::min(a, b) + " | " + std::max(a, b));
      if (kind == "feet_floor") { ++allowedContacts; continue; }
      if (kind == "self") { ++selfContacts; continue; }
      const std::string pair = std::min(a, b) + " | " + std::max(a, b);
      forbidden[pair] += force;
      if (!first) raw << ',';
      first = false;
      raw << '[' << Json(pair) << ',' << stamp << ',' << force << ']';
    }
    raw << "],\"ct_min\":" << ctMin << ",\"ct_max\":" << ctMax
        << ",\"contact_count\":" << count << ",\"read_errors\":" << readErrors << "}\n";
    forbiddenSamples += forbidden.size();
    for (auto it = active.begin(); it != active.end();) {
      if (!forbidden.count(it->first) || forbidden[it->first] < 5.0) {
        recorded.erase(it->first);
        it = active.erase(it);
      } else ++it;
    }
    for (const auto &item : forbidden) {
      maxForbiddenForce = std::max(maxForbiddenForce, item.second);
      forbiddenPairs.insert(item.first);
      if (item.second < 5.0) continue;
      const double duration = (active[item.first] += step);
      if (duration + 1e-9 < .02 || recorded.count(item.first)) continue;
      recorded.insert(item.first);
      ++violations;
      status << "{\"type\":\"collision\",\"time_s\":" << now
             << ",\"start_s\":" << now - duration << ",\"force_n\":" << item.second
             << ",\"active_duration_s\":" << duration << ",\"pair\":" << Json(item.first) << "}\n";
    }
    if (lastFlush < 0 || now - lastFlush >= .25 - 1e-9) {
      lastFlush = now;
      raw.flush();
      points.flush();
      if (!raw || !points) ++readErrors;
      status << "{\"type\":\"physics_heartbeat\",\"time_s\":" << now
             << ",\"last_flushed_sim_s\":" << now
             << ",\"messages\":" << frames << ",\"robot_contacts\":" << robotContacts
             << ",\"allowed_contacts\":" << allowedContacts << ",\"read_errors\":" << readErrors
             << ",\"max_message_gap_s\":" << maxGap << "}\n";
      status.flush();
      if (std::filesystem::exists(directory + "/STOP")) Finish("stop_file");
    }
  }

  void Finish(const std::string &reason) {
    if (finished) return;
    finished = true;
    raw.flush();
    points.flush();
    if (!raw || !points) ++readErrors;
    status << "{\"type\":\"summary\",\"observer\":\"direct_contacts_v1\",\"stop_reason\":" << Json(reason)
           << ",\"messages\":" << frames << ",\"received_messages\":" << frames
           << ",\"first_time_s\":" << firstTime << ",\"last_time_s\":" << lastTime
           << ",\"last_flushed_sim_s\":" << lastTime
           << ",\"physics_step_s\":" << step << ",\"max_message_gap_s\":" << maxGap
           << ",\"gaps_above_1_5ms\":" << gaps << ",\"late_physics_frames\":0,\"duplicate_physics_frames\":0"
           << ",\"non_increasing_update_count\":" << nonIncreasingUpdates
           << ",\"zero_contact_frames\":" << emptyFrames << ",\"read_errors\":" << readErrors
           << ",\"violations\":" << violations << ",\"robot_contacts\":" << robotContacts
           << ",\"allowed_contacts\":" << allowedContacts << ",\"self_contacts\":" << selfContacts
           << ",\"max_observed_force_n\":" << maxObservedForce
           << ",\"max_forbidden_force_n\":" << maxForbiddenForce
           << ",\"forbidden_contact_samples\":" << forbiddenSamples
           << ",\"observed_pair_count\":" << observedPairs.size() << ",\"point_rows\":" << pointRows
           << ",\"forbidden_pairs\":[";
    bool first = true;
    for (const auto &pair : forbiddenPairs) {
      if (!first) status << ',';
      first = false;
      status << Json(pair);
    }
    status << "]}\n";
    status.flush();
    raw.close();
    points.close();
    status.close();
  }

  std::string directory, expectedWorld;
  physics::WorldPtr world;
  physics::ContactManager *manager = nullptr;
  event::ConnectionPtr begin, end;
  std::ofstream raw, points, status;
  std::map<std::string, double> active;
  std::set<std::string> recorded, observedPairs, forbiddenPairs;
  bool relevantUpdate = false, finished = false, originalNeverDrop = false;
  unsigned long frames = 0, pointRows = 0, robotContacts = 0, allowedContacts = 0,
    selfContacts = 0, forbiddenSamples = 0, violations = 0, emptyFrames = 0,
    gaps = 0, nonIncreasingUpdates = 0, readErrors = 0;
  double firstTime = -1, lastTime = 0, lastFlush = -1, step = 0, maxGap = 0,
    maxObservedForce = 0, maxForbiddenForce = 0;
};
GZ_REGISTER_SYSTEM_PLUGIN(DirectContacts)
}  // namespace gazebo

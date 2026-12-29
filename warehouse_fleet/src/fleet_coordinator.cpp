#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <gz/msgs.hh>
#include <gz/transport/Node.hh>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;
using Navigate = nav2_msgs::action::NavigateToPose;

struct Point { double x, y; };
struct Pose { double x, y, z, yaw; };

constexpr Point LOAD{4.97, 13.65}, UNLOAD{12.29, -17.85};
constexpr Point APPROACH_LOAD{3.17, 13.65}, APPROACH_UNLOAD{10.49, -17.85};
constexpr Point WAIT_LOAD{2.0, 12.26}, WAIT_UNLOAD{9.44, -19.54};
constexpr double RELEASE_DISTANCE = 2.5;

double distance(double ax, double ay, double bx, double by) {
  return std::hypot(ax - bx, ay - by);
}

// Thread-safe CSV event log, same format as the Python version
class EventLog {
public:
  explicit EventLog(const std::string & path) : file_(path, std::ios::trunc) {}

  void add(const std::string & robot, const std::string & text) {
    const double now = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> guard(mutex_);
    file_ << std::fixed << now << "," << robot << ",\"" << text << "\"" << std::endl;
    std::cout << "[" << robot << "] " << text << std::endl;
  }

private:
  std::ofstream file_;
  std::mutex mutex_;
};

// Model poses and world services through gz-transport
class GazeboWorld {
public:
  GazeboWorld() {
    if (!node_.Subscribe("/world/warehouse/dynamic_pose/info", &GazeboWorld::onPoses, this)) {
      throw std::runtime_error("cannot subscribe to Gazebo poses");
    }
  }

  Pose pose(const std::string & model) {
    for (int i = 0; i < 100; ++i) {
      {
        std::lock_guard<std::mutex> guard(mutex_);
        auto it = poses_.find(model);
        if (it != poses_.end()) {return it->second;}
      }
      std::this_thread::sleep_for(100ms);
    }
    throw std::runtime_error("no pose for " + model);
  }

  void setPose(const std::string & model, const Pose & p) {
    gz::msgs::Pose request;
    request.set_name(model);
    request.mutable_position()->set_x(p.x);
    request.mutable_position()->set_y(p.y);
    request.mutable_position()->set_z(p.z);
    request.mutable_orientation()->set_z(std::sin(p.yaw / 2));
    request.mutable_orientation()->set_w(std::cos(p.yaw / 2));
    call("/world/warehouse/set_pose", request);
  }

  void pause(bool value) {
    gz::msgs::WorldControl request;
    request.set_pause(value);
    call("/world/warehouse/control", request);
  }

private:
  template<typename Request>
  void call(const std::string & service, const Request & request) {
    gz::msgs::Boolean reply;
    bool result = false;
    if (!node_.Request(service, request, 10000u, reply, result) || !result) {
      throw std::runtime_error("Gazebo service failed: " + service);
    }
  }

  void onPoses(const gz::msgs::Pose_V & msg) {
    std::lock_guard<std::mutex> guard(mutex_);
    for (const auto & p : msg.pose()) {
      const auto & q = p.orientation();
      const double yaw = std::atan2(
        2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z()));
      poses_[p.name()] = {p.position().x(), p.position().y(), p.position().z(), yaw};
    }
  }

  std::mutex mutex_;
  std::map<std::string, Pose> poses_;
  gz::transport::Node node_;  // declared last so it is destroyed first
};

struct Shared {
  EventLog log;
  GazeboWorld world;
  std::mutex load_wait, load, unload_wait, unload, docking;
  std::array<std::atomic<bool>, 3> loading{};
  std::atomic<bool> abort{false};
  std::string home_dir;
  std::array<std::atomic<bool>, 3> moving{}, returning{};
};

class Robot {
public:
  Robot(Shared & shared, int index, Point home)
  : shared_(shared), index_(index), name_("husky" + std::to_string(index + 1)), home_(home),
    node_(std::make_shared<rclcpp::Node>("coordinator", name_)),
    client_(rclcpp_action::create_client<Navigate>(node_, "navigate_to_pose")) {}

  void deliver() {
    while (index_ > 0 && !shared_.loading[index_ - 1]) {
      check();
      std::this_thread::sleep_for(500ms);
    }

    auto queue = acquire(shared_.load_wait, "load_wait");
    if (index_ > 0) {drive(WAIT_LOAD);}
    auto station = acquire(shared_.load, "load");
    queue.unlock();
    drive(APPROACH_LOAD);
    drive(LOAD);
    dock(LOAD, false);
    shared_.loading[index_] = true;
    arm("load");

    queue = acquire(shared_.unload_wait, "unload_wait");
    drive(WAIT_UNLOAD, &station, LOAD);
    station = acquire(shared_.unload, "unload");
    queue.unlock();
    drive(APPROACH_UNLOAD);
    drive(UNLOAD);
    dock(UNLOAD, true);
    arm("unload");

    shared_.returning[index_] = true;
    drive(home_, &station, UNLOAD);
    shared_.log.add(name_, "DELIVERY COMPLETE");
  }

private:
  using Lock = std::unique_lock<std::mutex>;

  void check() const {
    if (shared_.abort || !rclcpp::ok()) {throw std::runtime_error("stopped");}
  }

  Lock acquire(std::mutex & mutex, const std::string & label) {
    const auto began = std::chrono::steady_clock::now();
    Lock lock(mutex);
    check();
    const auto waited = std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::steady_clock::now() - began).count();
    shared_.log.add(name_, "waited " + std::to_string(waited) + " s for " + label);
    return lock;
  }

  enum class Outcome { Arrived, Failed, Yield };
  static constexpr double YIELD_DISTANCE = 3.0, RESUME_DISTANCE = 3.5;

  // Higher rank gives way. Robots going home give way to robots still delivering.
  int rank(int i) const { return shared_.returning[i] ? 10 + i : i; }

  double distanceTo(int other) {
    const Pose me = shared_.world.pose(name_);
    const Pose them = shared_.world.pose("husky" + std::to_string(other + 1));
    return distance(me.x, me.y, them.x, them.y);
  }

  // A moving robot with priority that is too close, or -1
  int conflict() {
    for (int i = 0; i < 3; ++i) {
      if (i != index_ && shared_.moving[i] && rank(i) < rank(index_) &&
        distanceTo(i) < YIELD_DISTANCE)
      {
        return i;
      }
    }
    return -1;
  }

  void yieldTo(int other) {
    shared_.log.add(name_, "yielding to husky" + std::to_string(other + 1));
    const auto limit = std::chrono::steady_clock::now() + 60s;
    while (shared_.moving[other] && distanceTo(other) < RESUME_DISTANCE &&
      std::chrono::steady_clock::now() < limit)
    {
      check();
      std::this_thread::sleep_for(200ms);
    }
  }

  // Drive to goal. A station lock is released once the robot has left it.
  void drive(Point goal, Lock * station = nullptr, Point from = {0, 0}) {
    shared_.log.add(
      name_, "driving to " + std::to_string(goal.x) + " " + std::to_string(goal.y));
    int failures = 0;
    while (failures < 3) {
      int blocker = -1;
      const Outcome outcome = navigate(goal, station, from, blocker);
      shared_.moving[index_] = false;
      if (outcome == Outcome::Arrived) {
        if (station && station->owns_lock()) {station->unlock();}
        return;
      }
      if (outcome == Outcome::Yield) {
        yieldTo(blocker);
        continue;
      }
      shared_.log.add(name_, "navigation failed, attempt " + std::to_string(++failures));
      std::this_thread::sleep_for(5s);
    }
    throw std::runtime_error(name_ + " could not reach its goal");
  }

  Outcome navigate(Point goal, Lock * station, Point from, int & blocker) {
    check();
    if (!client_->wait_for_action_server(60s)) {return Outcome::Failed;}

    Navigate::Goal request;
    request.pose.header.frame_id = "map";
    request.pose.pose.position.x = goal.x;
    request.pose.pose.position.y = goal.y;
    request.pose.pose.orientation.w = 1.0;

    std::optional<Point> current;
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.feedback_callback = [&current](auto, const auto & feedback) {
        const auto & p = feedback->current_pose.pose.position;
        current = Point{p.x, p.y};
      };

    auto sent = client_->async_send_goal(request, options);
    if (rclcpp::spin_until_future_complete(node_, sent, 30s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      return Outcome::Failed;
    }
    auto handle = sent.get();
    if (!handle) {return Outcome::Failed;}
    shared_.moving[index_] = true;
    auto result = client_->async_get_result(handle);
    while (rclcpp::spin_until_future_complete(node_, result, 100ms) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      check();
      if (station && station->owns_lock() && current &&
        distance(current->x, current->y, from.x, from.y) > RELEASE_DISTANCE)
      {
        station->unlock();
      }
      blocker = conflict();
      if (blocker >= 0) {
        auto cancel = client_->async_cancel_goal(handle);
        rclcpp::spin_until_future_complete(node_, cancel, 5s);
        rclcpp::spin_until_future_complete(node_, result, 10s);
        return Outcome::Yield;
      }
    }
    return result.get().code == rclcpp_action::ResultCode::SUCCEEDED ?
           Outcome::Arrived : Outcome::Failed;
  }

  // Simulated docking: move the robot (and its box) exactly onto the station
  void dock(Point station, bool carrying) {
    const Pose robot = shared_.world.pose(name_);
    const double error = distance(robot.x, robot.y, station.x, station.y);
    shared_.log.add(name_, "docking error " + std::to_string(error) + " m");

    std::lock_guard<std::mutex> guard(shared_.docking);
    Pose box{}, offset{};
    const std::string box_name = "cargo_" + name_;
    if (carrying) {
      box = shared_.world.pose(box_name);
      const double dx = box.x - robot.x, dy = box.y - robot.y;
      if (std::hypot(dx, dy) > 0.3 || box.z < 0.3) {
        throw std::runtime_error(name_ + ": box is not on the robot");
      }
      offset.x = std::cos(robot.yaw) * dx + std::sin(robot.yaw) * dy;
      offset.y = -std::sin(robot.yaw) * dx + std::cos(robot.yaw) * dy;
      offset.yaw = box.yaw - robot.yaw;
    }
    shared_.world.pause(true);
    shared_.world.setPose(name_, {station.x, station.y, 0.14, 0.0});
    if (carrying) {
      shared_.world.setPose(
        box_name, {station.x + offset.x, station.y + offset.y, box.z + 0.01, offset.yaw});
    }
    shared_.world.pause(false);
    std::this_thread::sleep_for(3s);
  }

  void arm(const std::string & job) {
    check();
    shared_.log.add(name_, job + "ing");
    const std::string command = "python3 " + shared_.home_dir +
      "/warehouse_ws/scripts/arm_job.py " + job + " " + name_;
    if (std::system(command.c_str()) != 0) {
      throw std::runtime_error(name_ + ": arm " + job + " failed");
    }
  }

  Shared & shared_;
  int index_;
  std::string name_;
  Point home_;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Navigate>::SharedPtr client_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  const char * env = std::getenv("HOME");
  const std::string home_dir = env ? env : ".";

  auto shared = std::unique_ptr<Shared>(new Shared{
      EventLog(home_dir + "/warehouse_ws/results/events_cpp.csv"),
      {}, {}, {}, {}, {}, {}, {}, {false}, home_dir});

  const YAML::Node homes = YAML::LoadFile(home_dir + "/warehouse_ws/homes.yaml");
  std::array<std::unique_ptr<Robot>, 3> robots;
  for (int i = 0; i < 3; ++i) {
    const auto home = homes["husky" + std::to_string(i + 1)];
    robots[i] = std::make_unique<Robot>(
      *shared, i, Point{home["x"].as<double>(), home["y"].as<double>()});
  }

  const auto began = std::chrono::steady_clock::now();
  std::array<std::thread, 3> threads;
  for (int i = 0; i < 3; ++i) {
    threads[i] = std::thread([&, i]() {
        try {
          robots[i]->deliver();
        } catch (const std::exception & error) {
          shared->abort = true;
          shared->log.add("husky" + std::to_string(i + 1), error.what());
        }
      });
  }
  for (auto & thread : threads) {thread.join();}

  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::steady_clock::now() - began).count();
  std::cout << (shared->abort ? "FAILED" : "Finished") << " in " << seconds << " s" << std::endl;
  const int status = shared->abort ? 1 : 0;
  rclcpp::shutdown();
  return status;
}

// SMACC2 implementation of the same scenario as hotel_bt.cpp.
// This optional package requires the separately-built SMACC2 framework.
#include <smacc2/smacc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cstdlib>
#include <string>

namespace hotel_smacc2 {
namespace sc = boost::statechart;
namespace mpl = boost::mpl;
using namespace smacc2;
using namespace smacc2::default_transition_tags;

struct EvNeedClean : sc::event<EvNeedClean> {};
struct EvNoStain : sc::event<EvNoStain> {};
struct EvTryAgain : sc::event<EvTryAgain> {};
struct EvCleaned : sc::event<EvCleaned> {};
struct EvFailed : sc::event<EvFailed> {};
struct EvFinished : sc::event<EvFinished> {};

struct Mission {
  bool pillows = false;
  bool sheets = true;
  bool stained = true;
  bool summer = true;
  int tries = 0;
  int succeed_at = 2;
};
inline Mission & room() { static Mission m; return m; }

struct StInspect;
struct StClean;
struct StMakeBed;
struct StDone;
struct StError;
struct SmHotel : smacc2::SmaccStateMachineBase<SmHotel, StInspect> {
  using SmaccStateMachineBase::SmaccStateMachineBase;
  void onInitialize() override {}
};

struct StInspect : smacc2::SmaccState<StInspect, SmHotel> {
  using SmaccState::SmaccState;
  typedef mpl::list<Transition<EvNeedClean, StClean, SUCCESS>,
                    Transition<EvNoStain, StMakeBed, SUCCESS>> reactions;
  static void staticConfigure() {}
  void onEntry() {
    auto & m = room();
    if (!m.pillows) { m.pillows = true; RCLCPP_INFO(getLogger(), "Restock pillows"); }
    if (!m.sheets) { m.sheets = true; RCLCPP_INFO(getLogger(), "Restock sheets"); }
    if (m.stained) this->postEvent<EvNeedClean>();
    else this->postEvent<EvNoStain>();
  }
};

struct StClean : smacc2::SmaccState<StClean, SmHotel> {
  using SmaccState::SmaccState;
  typedef mpl::list<Transition<EvTryAgain, StClean, SUCCESS>,
                    Transition<EvCleaned, StMakeBed, SUCCESS>,
                    Transition<EvFailed, StError, ABORT>> reactions;
  static void staticConfigure() {}
  void onEntry() {
    auto & m = room();
    ++m.tries;
    RCLCPP_INFO(getLogger(), "Cleaning attempt %d/3", m.tries);
    if (m.tries >= m.succeed_at) {
      m.stained = false;
      this->postEvent<EvCleaned>();
    } else if (m.tries < 3) {
      this->postEvent<EvTryAgain>();
    } else {
      this->postEvent<EvFailed>();
    }
  }
};

struct StMakeBed : smacc2::SmaccState<StMakeBed, SmHotel> {
  using SmaccState::SmaccState;
  typedef mpl::list<Transition<EvFinished, StDone, SUCCESS>> reactions;
  static void staticConfigure() {}
  void onEntry() {
    RCLCPP_INFO(getLogger(), "Replace linen");
    RCLCPP_INFO(getLogger(), "Install %s duvet", room().summer ? "light" : "warm");
    this->postEvent<EvFinished>();
  }
};

struct StDone : smacc2::SmaccState<StDone, SmHotel> {
  using SmaccState::SmaccState;
  static void staticConfigure() {}
  void onEntry() { RCLCPP_INFO(getLogger(), "Hotel room mission completed"); }
};
struct StError : smacc2::SmaccState<StError, SmHotel> {
  using SmaccState::SmaccState;
  static void staticConfigure() {}
  void onEntry() { RCLCPP_ERROR(getLogger(), "Could not remove stain in 3 tries"); }
};
} // namespace hotel_smacc2

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  if (argc > 1) hotel_smacc2::room().succeed_at = std::max(1, std::atoi(argv[1]));
  if (argc > 2) hotel_smacc2::room().summer = std::string(argv[2]) != "winter";
  smacc2::run<hotel_smacc2::SmHotel>();
  return 0;
}

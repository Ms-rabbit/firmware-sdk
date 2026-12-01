/*!
    \file       test_motion_noexcept.cpp
    \brief      编译门禁：在 -fno-exceptions -fno-rtti 下验证 sdk::motion 全部公开头文件
*/

#include "sdk/motion/joint.hpp"
#include "sdk/motion/joint_actuator.hpp"
#include "sdk/motion/joint_controller.hpp"
#include "sdk/motion/joint_types.hpp"

namespace {

class StubMotorDriver final : public sdk::motor::IMotorDriver {
public:
    sdk::motor::InitResult init() noexcept override { return sdk::motor::InitResult::Success; }
    void                   poll(uint32_t) noexcept override {}
    sdk::motor::SendResult submit(const sdk::motor::Command&) noexcept override
    {
        return sdk::motor::SendResult::Queued;
    }
    sdk::motor::SendResult   enable() noexcept override { return sdk::motor::SendResult::Queued; }
    sdk::motor::SendResult   disable() noexcept override { return sdk::motor::SendResult::Queued; }
    sdk::motor::SendResult   stop() noexcept override { return sdk::motor::SendResult::Queued; }
    sdk::motor::SendResult   clearFault() noexcept override { return sdk::motor::SendResult::Queued; }
    bool                     readState(sdk::motor::MotorState& out) const noexcept override
    {
        out        = sdk::motor::MotorState{};
        out.online = true;
        return true;
    }
    sdk::motor::ControlState controlState() const noexcept override { return sdk::motor::ControlState::Enabled; }
    bool                     isOnline() const noexcept override { return true; }
};

} // namespace

int main()
{
    using namespace sdk::motion;

    StubMotorDriver driver{};
    JointConfig     cfg{};
    cfg.use_external_encoder = false;

    JointActuator actuator{driver, cfg};
    actuator.tick(10U);
    (void)actuator.calibrateZero();

    JointCommand cmd{};
    cmd.mode          = JointMode::Position;
    cmd.position_urad = degToUrad(10.0f);
    cmd.deadline_ms   = 50U;
    (void)actuator.target(cmd, 1U, 10U);
    actuator.tick(11U);

    return actuator.isOnline() ? 0 : 1;
}

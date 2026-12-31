/**
 * @file checkpoint.cpp
 * @brief The Checkpoint leaf and the desk its question and answer pass over.
 */

#include "g1_orchestration/checkpoint.hpp"

#include <utility>

namespace g1_orchestration
{

void CheckpointDesk::ask(std::string step)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    step_ = std::move(step);
    answer_.reset();
    asked_anew_ = true;
}

bool CheckpointDesk::answer(const std::string& step, CheckpointAnswer answer)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    if (step_.empty() || step != step_)
    {
        return false;
    }
    answer_ = std::move(answer);
    return true;
}

std::optional<CheckpointAnswer> CheckpointDesk::take()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    if (answer_)
    {
        step_.clear();
    }
    return std::exchange(answer_, std::nullopt);
}

void CheckpointDesk::close()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    step_.clear();
    answer_.reset();
    asked_anew_ = false;
}

bool CheckpointDesk::askedAnew()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(asked_anew_, false);
}

bool CheckpointDesk::answered() const
{
    const std::lock_guard<std::mutex> lock(mutex_);
    return answer_.has_value();
}

Checkpoint::Checkpoint(
    const std::string& name, const BT::NodeConfig& config, const RosContext& context)
  : BT::StatefulActionNode(name, config)
  , desk_(context.checkpoints)
  , stop_(context.stop)
  , wait_s_(context.checkpoint_wait_s)
{}

BT::PortsList Checkpoint::providedPorts()
{
    return { BT::InputPort<std::string>("step", "The step whose work is checked, such as s2.") };
}

BT::NodeStatus Checkpoint::onStart()
{
    setFailureText({});
    const auto step = getInput<std::string>("step");
    if (desk_ == nullptr || !step)
    {
        setFailureText("nobody takes answers to a checkpoint here");
        return BT::NodeStatus::FAILURE;
    }
    desk_->ask(*step);
    until_ = Clock::now() +
             std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(wait_s_));
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Checkpoint::onRunning()
{
    if (windingDown(stop_))
    {
        desk_->close();
        setFailureText("stopped");
        return BT::NodeStatus::FAILURE;
    }
    if (const auto answer = desk_->take())
    {
        if (answer->verdict == Verdict::kFails)
        {
            setFailureText(answer->reason.empty() ? "it did not do its work" : answer->reason);
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
    }
    if (Clock::now() < until_)
    {
        return BT::NodeStatus::RUNNING;
    }
    desk_->close();
    return BT::NodeStatus::SUCCESS;
}

void Checkpoint::onHalted() { desk_->close(); }

}  // namespace g1_orchestration

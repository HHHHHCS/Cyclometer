#include "fsm.hpp"

namespace Power
{
Fsm::Fsm(StateContext& context)
    : context_(context)
{
}

void Fsm::start()
{
    current_ = &stateFor(PowerState::BOOT);
    pending_.reset();
    last_transition_ = Transition();
    transition_count_ = 0;
    current_->onEnter(context_);
}

void Fsm::requestTransition(const PowerState target)
{
    pending_ = target;
}

bool Fsm::applyPendingTransition()
{
    if (!pending_.has_value())
    {
        return false;
    }

    const PowerState target = *pending_;
    pending_.reset();
    if (current_ == nullptr || target == current_->id())
    {
        return false;
    }

    const State* const previous = current_;
    previous->onExit(context_);

    current_ = &stateFor(target);
    last_transition_.changed = true;
    last_transition_.from = previous->id();
    last_transition_.to = target;
    transition_count_++;

    current_->onEnter(context_);
    return true;
}

bool Fsm::dispatch(const PowerEvent event)
{
    if (current_ == nullptr)
    {
        start();
    }

    current_->onEvent(context_, event);
    return applyPendingTransition();
}

bool Fsm::tick(const uint64_t now_ms)
{
    if (current_ == nullptr)
    {
        start();
    }

    current_->onTick(context_, now_ms);
    return applyPendingTransition();
}

PowerState Fsm::currentState() const
{
    return current_ != nullptr ? current_->id() : PowerState::BOOT;
}
}  // namespace Power

#pragma once


#include <cstdint>
#include <functional>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>


template<typename T>
class Publisher
{
    public:
        using Subscriber = std::function<void(const T&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        Publisher() = default;
        ~Publisher() = default;

        SubscriptionId subscribe(Subscriber subscriber)
        {
            if (!subscriber)
            {
                return kInvalidSubscriptionId;
            }

            std::lock_guard<std::mutex> lock(subscribers_mutex_);
            const SubscriptionId subscription_id = next_subscription_id_++;
            subscribers_.emplace(subscription_id, std::move(subscriber));
            return subscription_id;
        }

        bool unsubscribe(const SubscriptionId subscription_id)
        {
            if (subscription_id == kInvalidSubscriptionId)
            {
                return false;
            }

            std::lock_guard<std::mutex> lock(subscribers_mutex_);
            return subscribers_.erase(subscription_id) == 1;
        }

        void publish(const T& data)
        {
            std::vector<Subscriber> callbacks;
            {
                std::lock_guard<std::mutex> lock(subscribers_mutex_);
                callbacks.reserve(subscribers_.size());
                for (const auto& entry : subscribers_)
                {
                    callbacks.emplace_back(entry.second);
                }
            }

            for (const auto& callback : callbacks)
            {
                callback(data);
            }
        }

    private:
        mutable std::mutex subscribers_mutex_;
        SubscriptionId next_subscription_id_ = 1;
        std::unordered_map<SubscriptionId, Subscriber> subscribers_;
};

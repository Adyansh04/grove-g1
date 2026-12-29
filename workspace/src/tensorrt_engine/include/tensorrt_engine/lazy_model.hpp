#pragma once

#include <chrono>
#include <exception>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace tensorrt_engine
{

/**
 * @class LazyModel
 * @brief A model that loads when it is first asked for and can be freed while nobody uses it.
 * @details A load that failed is not tried again for a while: requests that waited for a long
 * failing build would otherwise start it again one by one.
 *
 * @warning Not thread-safe: one call at a time.
 * @tparam Model What is loaded.
 */
template <typename Model>
class LazyModel
{
public:
    using Clock = std::chrono::steady_clock;

    /**
     * @brief Loads nothing yet.
     * @param load Makes the model, or throws.
     * @param retry_after How long a failed load is answered with its reason.
     */
    LazyModel(std::function<std::unique_ptr<Model>()> load, Clock::duration retry_after)
      : load_(std::move(load))
      , retry_after_(retry_after)
    {}

    /**
     * @brief The model, loaded now if it is not.
     * @return The model, until freeIfIdle() frees it.
     * @throws std::exception What the load threw.
     * @throws std::runtime_error Why the last load failed, while it is not tried again.
     */
    [[nodiscard]] Model& get()
    {
        if (!model_)
        {
            if (failure_ && Clock::now() - failed_at_ < retry_after_)
            {
                throw std::runtime_error(*failure_);
            }
            try
            {
                model_ = load_();
            }
            catch (const std::exception& e)
            {
                failure_ = e.what();
                // When it ended: a long failed build must not count as long ago for those it kept
                // waiting.
                failed_at_ = Clock::now();
                throw;
            }
            failure_.reset();
        }
        last_used_ = Clock::now();
        return *model_;
    }

    /**
     * @brief Frees the model if it was not asked for lately.
     * @param idle How long without a get() counts as idle.
     * @return Whether it was freed.
     */
    bool freeIfIdle(Clock::duration idle)
    {
        if (!model_ || Clock::now() - last_used_ < idle)
        {
            return false;
        }
        model_.reset();
        return true;
    }

private:
    std::function<std::unique_ptr<Model>()> load_;
    Clock::duration                         retry_after_;
    std::unique_ptr<Model>                  model_;
    Clock::time_point                       last_used_;
    std::optional<std::string>              failure_;
    Clock::time_point                       failed_at_;
};

}  // namespace tensorrt_engine

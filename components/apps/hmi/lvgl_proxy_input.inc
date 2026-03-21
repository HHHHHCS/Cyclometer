        void resetFlushStats()
        {
            flush_submit_count_ = 0;
            flush_commit_count_ = 0;
            flush_nochange_count_ = 0;
            flush_full_commit_count_ = 0;
            flush_partial_commit_count_ = 0;
            flush_error_count_ = 0;
            last_flush_width_ = 0;
            last_flush_height_ = 0;
            last_commit_valid_ = false;
        }

        enum DisplayRefreshMode resolveRefreshMode()
        {
            const bool force_full = force_full_refresh_.exchange(false, std::memory_order_relaxed);

            if (force_full || refresh_policy_ == RefreshPolicy::FULL_ONLY)
            {
                return DISPLAY_REFRESH_MODE_FULL;
            }

            return DISPLAY_REFRESH_MODE_PARTIAL;
        }

        const char *uiPageToText(const UIPage page) const
        {
            switch (page)
            {
                case UIPage::MAP:
                {
                    return "MAP";
                }
                case UIPage::SETTINGS:
                {
                    return "SETTINGS";
                }
                case UIPage::SYSTEM:
                default:
                {
                    return "SYSTEM";
                }
            }
        }

        const char *inputKeyToText(const enum InputKeyID key_id) const
        {
            switch (key_id)
            {
                case INPUT_KEY_0:
                {
                    return "KEY0";
                }
                case INPUT_KEY_1:
                {
                    return "KEY1";
                }
                case INPUT_KEY_2:
                {
                    return "KEY2";
                }
                case INPUT_KEY_3:
                {
                    return "KEY3";
                }
                case INPUT_KEY_NONE:
                default:
                {
                    return "KEYNONE";
                }
            }
        }

        const char *inputPressToText(const enum InputKeyEventType event_type) const
        {
            switch (event_type)
            {
                case INPUT_KEY_EVENT_SHORT_PRESS:
                {
                    return "SHORT";
                }
                case INPUT_KEY_EVENT_LONG_PRESS:
                {
                    return "LONG";
                }
                case INPUT_KEY_EVENT_PRESS:
                {
                    return "PRESS";
                }
                case INPUT_KEY_EVENT_NONE:
                default:
                {
                    return "NONE";
                }
            }
        }

        const char *settingsItemToText(const SettingsItem item) const
        {
            switch (item)
            {
                case SettingsItem::ORIENTATION:
                {
                    return "ORIENTATION";
                }
                case SettingsItem::INVERT:
                {
                    return "INVERT";
                }
                case SettingsItem::THRESHOLD:
                case SettingsItem::ITEM_MAX:
                default:
                {
                    return "THRESHOLD";
                }
            }
        }

        const char *systemItemToText(const SystemItem item) const
        {
            switch (item)
            {
                case SystemItem::FORCE_FULL:
                {
                    return "FORCE_FULL";
                }
                case SystemItem::RESET_STATS:
                {
                    return "RESET_STATS";
                }
                case SystemItem::REFRESH_POLICY:
                case SystemItem::ITEM_MAX:
                default:
                {
                    return "REFRESH_POLICY";
                }
            }
        }

        const char *boolToOnOffText(const bool value) const
        {
            return value ? "ON" : "OFF";
        }

        void logKeyflow(const UIPage page,
                        const enum InputKeyID key_id,
                        const enum InputKeyEventType press_type,
                        const char *action,
                        const char *before_value = nullptr,
                        const char *after_value = nullptr) const
        {
            if (action == nullptr)
            {
                return;
            }

            const bool has_value_change = before_value != nullptr
                && after_value != nullptr
                && std::strcmp(before_value, after_value) != 0;

            if (has_value_change)
            {
                PLATFORM_LOGI(kLvglProxyLogTag,
                              "keyflow page=%s key=%s press=%s action=%s value=%s->%s",
                              uiPageToText(page),
                              inputKeyToText(key_id),
                              inputPressToText(press_type),
                              action,
                              before_value,
                              after_value);
                return;
            }

            PLATFORM_LOGI(kLvglProxyLogTag,
                          "keyflow page=%s key=%s press=%s action=%s",
                          uiPageToText(page),
                          inputKeyToText(key_id),
                          inputPressToText(press_type),
                          action);
        }

        void logSelectionChange(const UIPage page,
                                const enum InputKeyID key_id,
                                const enum InputKeyEventType press_type,
                                const char *action) const
        {
            logKeyflow(page, key_id, press_type, action);
        }

        void logSettingValueChange(const UIPage page,
                                   const enum InputKeyID key_id,
                                   const enum InputKeyEventType press_type,
                                   const SettingsItem item,
                                   const UISettings &before_settings,
                                   const UISettings &after_settings) const
        {
            switch (item)
            {
                case SettingsItem::ORIENTATION:
                {
                    logKeyflow(page,
                               key_id,
                               press_type,
                               "SET_ORIENTATION",
                               orientationModeToText(before_settings.orientation_mode),
                               orientationModeToText(after_settings.orientation_mode));
                    break;
                }
                case SettingsItem::INVERT:
                {
                    logKeyflow(page,
                               key_id,
                               press_type,
                               "SET_INVERT",
                               boolToOnOffText(before_settings.invert_colors),
                               boolToOnOffText(after_settings.invert_colors));
                    break;
                }
                case SettingsItem::THRESHOLD:
                case SettingsItem::ITEM_MAX:
                default:
                {
                    char before_value[8];
                    char after_value[8];
                    (void)snprintf(before_value,
                                   sizeof(before_value),
                                   "%u",
                                   static_cast<unsigned int>(before_settings.mono_threshold));
                    (void)snprintf(after_value,
                                   sizeof(after_value),
                                   "%u",
                                   static_cast<unsigned int>(after_settings.mono_threshold));
                    logKeyflow(page,
                               key_id,
                               press_type,
                               "SET_THRESHOLD",
                               before_value,
                               after_value);
                    break;
                }
            }
        }

        void applySystemAction(const UIPage page,
                               const enum InputKeyID key_id,
                               const enum InputKeyEventType press_type,
                               const bool long_press)
        {
            const SystemItem system_item = router_.currentSystemItem();
            const RefreshPolicy previous_policy = refresh_policy_;

            switch (system_item)
            {
                case SystemItem::FORCE_FULL:
                {
                    force_full_refresh_.store(true, std::memory_order_relaxed);
                    break;
                }
                case SystemItem::RESET_STATS:
                {
                    resetFlushStats();
                    if (long_press)
                    {
                        force_full_refresh_.store(true, std::memory_order_relaxed);
                    }
                    break;
                }
                case SystemItem::REFRESH_POLICY:
                {
                    if (long_press)
                    {
                        refresh_policy_ = RefreshPolicy::AUTO;
                    }
                    else
                    {
                        refresh_policy_ = refresh_policy_ == RefreshPolicy::AUTO
                            ? RefreshPolicy::FULL_ONLY
                            : RefreshPolicy::AUTO;
                    }
                    force_full_refresh_.store(true, std::memory_order_relaxed);
                    break;
                }
                default:
                {
                    break;
                }
            }

            system_dirty_ = true;

            if (system_item == SystemItem::REFRESH_POLICY)
            {
                logKeyflow(page,
                           key_id,
                           press_type,
                           "REFRESH_POLICY",
                           refreshPolicyToText(previous_policy),
                           refreshPolicyToText(refresh_policy_));
                return;
            }

            logKeyflow(page,
                       key_id,
                       press_type,
                       systemItemToText(system_item));
        }

        void applySelectedSettingAction(const UIPage page,
                                        const enum InputKeyID key_id,
                                        const enum InputKeyEventType press_type)
        {
            const SettingsItem settings_item = router_.currentSettingsItem();
            const UISettings before_settings = store_.currentSettings();

            switch (settings_item)
            {
                case SettingsItem::ORIENTATION:
                {
                    store_.toggleOrientation();
                    break;
                }
                case SettingsItem::INVERT:
                {
                    store_.toggleInvertColors();
                    break;
                }
                case SettingsItem::THRESHOLD:
                {
                    store_.cycleThreshold();
                    break;
                }
                default:
                {
                    break;
                }
            }

            const UISettings after_settings = store_.currentSettings();

            settings_dirty_ = true;
            system_dirty_ = true;
            force_full_refresh_.store(true, std::memory_order_relaxed);

            logSettingValueChange(page,
                                  key_id,
                                  press_type,
                                  settings_item,
                                  before_settings,
                                  after_settings);
        }

        void clearPendingInputEvents()
        {
            const std::lock_guard<std::mutex> lock(pending_input_mutex_);
            pending_input_events_.clear();
        }

        void enqueuePendingInputEvent(const InputKeyEvent &event)
        {
            {
                const std::lock_guard<std::mutex> lock(pending_input_mutex_);
                pending_input_events_.push_back(event);
            }

            pending_input_cv_.notify_one();
        }

        void drainPendingInputEvents()
        {
            std::deque<InputKeyEvent> pending_events;

            {
                const std::lock_guard<std::mutex> lock(pending_input_mutex_);
                if (pending_input_events_.empty())
                {
                    return;
                }

                pending_events.swap(pending_input_events_);
            }

            for (const InputKeyEvent &event : pending_events)
            {
                handleKeyEvent(event);
            }
        }

        void waitForPendingInputOrTimeout()
        {
            std::unique_lock<std::mutex> lock(pending_input_mutex_);
            pending_input_cv_.wait_for(lock,
                                       kRenderInterval,
                                       [this]()
                                       {
                                           return stop_flag_.load(std::memory_order_acquire)
                                               || !pending_input_events_.empty();
                                       });
        }

        void inputLoop()
        {
            while (!stop_flag_.load(std::memory_order_acquire))
            {
                InputKeyEvent event = {
                    .key_id = INPUT_KEY_NONE,
                    .event_type = INPUT_KEY_EVENT_NONE,
                    .duration_ms = 0,
                };

                if (input_dev_read_key_event(INPUT_DEV_0, &event) != 0)
                {
                    std::this_thread::sleep_for(kInputReadIdleInterval);
                    continue;
                }

                if (event.event_type == INPUT_KEY_EVENT_NONE)
                {
                    std::this_thread::sleep_for(kInputReadIdleInterval);
                    continue;
                }

                enqueuePendingInputEvent(event);
            }
        }

        void handleKeyEvent(const InputKeyEvent &event)
        {
            if (event.event_type == INPUT_KEY_EVENT_NONE)
            {
                return;
            }

            if (event.key_id == INPUT_KEY_0 && event.event_type == INPUT_KEY_EVENT_SHORT_PRESS)
            {
                const UIPage previous_page = router_.currentPage();
                router_.nextPage();
                page_dirty_ = true;
                settings_dirty_ = true;
                system_dirty_ = true;
                force_full_refresh_.store(true, std::memory_order_relaxed);

                char action[32];
                (void)snprintf(action,
                               sizeof(action),
                               "PAGE_NEXT->%s",
                               uiPageToText(router_.currentPage()));
                logKeyflow(previous_page,
                           event.key_id,
                           event.event_type,
                           action);
                return;
            }

            if (event.key_id == INPUT_KEY_1 && event.event_type == INPUT_KEY_EVENT_SHORT_PRESS)
            {
                const UIPage current_page = router_.currentPage();

                if (current_page == UIPage::SETTINGS)
                {
                    router_.nextSettingsItem();
                    settings_dirty_ = true;
                    system_dirty_ = true;
                    logSelectionChange(current_page,
                                       event.key_id,
                                       event.event_type,
                                       "SETTING_SELECT");
                }
                else if (current_page == UIPage::SYSTEM)
                {
                    router_.nextSystemItem();
                    system_dirty_ = true;
                    logSelectionChange(current_page,
                                       event.key_id,
                                       event.event_type,
                                       "SYSTEM_SELECT");
                }
                else
                {
                    const UISettings before_settings = store_.currentSettings();
                    store_.toggleOrientation();
                    const UISettings after_settings = store_.currentSettings();
                    settings_dirty_ = true;
                    system_dirty_ = true;
                    force_full_refresh_.store(true, std::memory_order_relaxed);
                    logSettingValueChange(current_page,
                                          event.key_id,
                                          event.event_type,
                                          SettingsItem::ORIENTATION,
                                          before_settings,
                                          after_settings);
                }
                return;
            }

            if (event.key_id != INPUT_KEY_3)
            {
                return;
            }

            if (router_.currentPage() == UIPage::MAP)
            {
                if (event.event_type == INPUT_KEY_EVENT_SHORT_PRESS)
                {
                    store_.toggleChronoPause();
                    logKeyflow(UIPage::MAP,
                               event.key_id,
                               event.event_type,
                               "CHRONO_TOGGLE");
                }
                else if (event.event_type == INPUT_KEY_EVENT_LONG_PRESS)
                {
                    store_.resetChrono();
                    logKeyflow(UIPage::MAP,
                               event.key_id,
                               event.event_type,
                               "CHRONO_RESET");
                }
                return;
            }

            if (router_.currentPage() == UIPage::SYSTEM)
            {
                if (event.event_type == INPUT_KEY_EVENT_SHORT_PRESS)
                {
                    applySystemAction(UIPage::SYSTEM,
                                      event.key_id,
                                      event.event_type,
                                      false);
                }
                else if (event.event_type == INPUT_KEY_EVENT_LONG_PRESS)
                {
                    applySystemAction(UIPage::SYSTEM,
                                      event.key_id,
                                      event.event_type,
                                      true);
                }
                return;
            }

            if (event.event_type == INPUT_KEY_EVENT_SHORT_PRESS)
            {
                applySelectedSettingAction(UIPage::SETTINGS,
                                           event.key_id,
                                           event.event_type);
            }
            else if (event.event_type == INPUT_KEY_EVENT_LONG_PRESS)
            {
                router_.nextSettingsItem();
                settings_dirty_ = true;
                logSelectionChange(UIPage::SETTINGS,
                                   event.key_id,
                                   event.event_type,
                                   "SETTING_SELECT");
            }
        }

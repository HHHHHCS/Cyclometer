        Navigation::OfflineMapViewportResponse buildEmptyOfflineViewportResponse() const
        {
            Navigation::OfflineMapViewportResponse response;
            response.package_status = Navigation::OfflineMapService::instance().getPackageStatus();
            response.viewport_status = Navigation::OfflineMapViewportStatus::VIEW_UNAVAILABLE;
            response.orientation_mode = Navigation::OfflineMapOrientationMode::NORTH_UP;
            response.road_overlay_state = Navigation::OfflineMapRoadOverlayState::EMPTY;
            response.road_overlay_format = Navigation::OfflineMapRoadOverlayFormat::NONE;
            return response;
        }

        Navigation::OfflineMapViewportResponse queryOfflineMapViewport(const UISnapshot &snapshot,
                                                                       const MapMode mode) const
        {
            if (map_canvas_width_ == 0
                || map_canvas_height_ == 0
                || !snapshot.latitude_longitude_valid
                || !std::isfinite(snapshot.latitude_wgs84)
                || !std::isfinite(snapshot.longitude_wgs84))
            {
                return buildEmptyOfflineViewportResponse();
            }

            Navigation::OfflineMapViewportRequest request;
            request.center_lat_wgs84 = snapshot.latitude_wgs84;
            request.center_lon_wgs84 = snapshot.longitude_wgs84;
            request.viewport_width_px = map_canvas_width_;
            request.viewport_height_px = map_canvas_height_;
            request.heading_valid = mode == MapMode::FOLLOW_HEADING_UP && snapshot.heading_valid;
            request.heading_deg = snapshot.heading_deg;
            return Navigation::OfflineMapService::instance().evaluateViewport(request);
        }

        void drawOfflineRoadOverlay(const Navigation::OfflineMapViewportResponse &response)
        {
            if (map_canvas_buffer_ == nullptr
                || response.road_overlay_state != Navigation::OfflineMapRoadOverlayState::READY
                || response.road_overlay_format != Navigation::OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW
                || response.road_overlay_width_px != map_canvas_width_
                || response.road_overlay_height_px != map_canvas_height_)
            {
                return;
            }

            const size_t row_bytes = (static_cast<size_t>(response.road_overlay_width_px) + 7u) / 8u;
            const size_t required_bytes = row_bytes * response.road_overlay_height_px;
            if (response.road_overlay_payload.size() < required_bytes)
            {
                return;
            }

            for (uint16_t y = 0; y < response.road_overlay_height_px; ++y)
            {
                for (uint16_t x = 0; x < response.road_overlay_width_px; ++x)
                {
                    const size_t byte_index = static_cast<size_t>(y) * row_bytes + (x / 8u);
                    const uint8_t bit_mask = static_cast<uint8_t>(1u << (x % 8u));
                    if ((response.road_overlay_payload[byte_index] & bit_mask) == 0)
                    {
                        continue;
                    }

                    map_canvas_buffer_[static_cast<size_t>(y) * map_canvas_width_ + x] = lv_color_black();
                }
            }
        }

        void drawMapGrid()
        {
            if (map_canvas_width_ == 0 || map_canvas_height_ == 0)
            {
                return;
            }

            lv_draw_line_dsc_t line_desc;
            lv_draw_line_dsc_init(&line_desc);
            line_desc.color = lv_color_black();
            line_desc.width = 1;
            line_desc.opa = LV_OPA_COVER;

            for (uint16_t x = 0; x < map_canvas_width_; x += 32)
            {
                const lv_point_t points[2] = {
                    {static_cast<lv_coord_t>(x), 0},
                    {static_cast<lv_coord_t>(x), static_cast<lv_coord_t>(map_canvas_height_ - 1)},
                };
                lv_canvas_draw_line(map_canvas_, points, 2, &line_desc);
            }

            for (uint16_t y = 0; y < map_canvas_height_; y += 30)
            {
                const lv_point_t points[2] = {
                    {0, static_cast<lv_coord_t>(y)},
                    {static_cast<lv_coord_t>(map_canvas_width_ - 1), static_cast<lv_coord_t>(y)},
                };
                lv_canvas_draw_line(map_canvas_, points, 2, &line_desc);
            }
        }

        void drawMapScaleBar()
        {
            int bar_left = 8;
            int bar_length;
            int max_length;
            int bar_bottom;
            const lv_coord_t tick_height = 4;

            if (map_canvas_width_ < 24 || map_canvas_height_ < 24)
            {
                return;
            }

            bar_length = std::min<int>(56,
                                       std::max<int>(24,
                                                     static_cast<int>(map_canvas_width_ / 5u)));
            max_length = static_cast<int>(map_canvas_width_) - bar_left - 3;
            if (max_length < 8)
            {
                return;
            }

            if (bar_length > max_length)
            {
                bar_length = max_length;
            }

            bar_bottom = static_cast<int>(map_canvas_height_) - 12;
            if (bar_bottom < 8)
            {
                return;
            }

            const lv_coord_t bar_left_coord = static_cast<lv_coord_t>(bar_left);
            const lv_coord_t bar_bottom_coord = static_cast<lv_coord_t>(bar_bottom);
            const lv_coord_t bar_length_coord = static_cast<lv_coord_t>(bar_length);

            lv_draw_line_dsc_t bar_desc;
            lv_draw_line_dsc_init(&bar_desc);
            bar_desc.color = lv_color_black();
            bar_desc.width = 2;
            bar_desc.opa = LV_OPA_COVER;

            const lv_point_t main_bar[2] = {
                {bar_left_coord, bar_bottom_coord},
                {(lv_coord_t)(bar_left_coord + bar_length_coord), bar_bottom_coord},
            };
            const lv_point_t left_tick[2] = {
                {bar_left_coord, (lv_coord_t)(bar_bottom_coord - tick_height)},
                {bar_left_coord, (lv_coord_t)(bar_bottom_coord + tick_height)},
            };
            const lv_point_t right_tick[2] = {
                {(lv_coord_t)(bar_left_coord + bar_length_coord),
                 (lv_coord_t)(bar_bottom_coord - tick_height)},
                {(lv_coord_t)(bar_left_coord + bar_length_coord),
                 (lv_coord_t)(bar_bottom_coord + tick_height)},
            };

            lv_canvas_draw_line(map_canvas_, main_bar, 2, &bar_desc);
            lv_canvas_draw_line(map_canvas_, left_tick, 2, &bar_desc);
            lv_canvas_draw_line(map_canvas_, right_tick, 2, &bar_desc);

            lv_draw_label_dsc_t text_desc;
            lv_draw_label_dsc_init(&text_desc);
            text_desc.color = lv_color_black();
            text_desc.opa = LV_OPA_COVER;
            text_desc.font = LV_FONT_DEFAULT;

            lv_canvas_draw_text(map_canvas_,
                                bar_left_coord,
                                (lv_coord_t)(bar_bottom_coord - 16),
                                (lv_coord_t)(bar_length_coord + 24),
                                &text_desc,
                                "50m");
        }

        void drawMapTrack(const UISnapshot &snapshot,
                          const MapMode mode)
        {
            std::vector<lv_point_t> pixel_points;
            std::vector<float> transformed_x;
            std::vector<float> transformed_y;
            float min_x = std::numeric_limits<float>::max();
            float max_x = std::numeric_limits<float>::lowest();
            float min_y = std::numeric_limits<float>::max();
            float max_y = std::numeric_limits<float>::lowest();

            if (map_canvas_width_ < 4 || map_canvas_height_ < 4)
            {
                return;
            }

            const float margin = static_cast<float>(map_canvas_margin_);
            const float max_pixel_x = static_cast<float>(map_canvas_width_ - 1u);
            const float max_pixel_y = static_cast<float>(map_canvas_height_ - 1u);

            if (snapshot.track_points.size() < 2)
            {
                return;
            }

            const TrackPoint &center = snapshot.track_points.back();
            const float center_lat_rad = static_cast<float>(center.latitude * (kPi / 180.0f));
            const float heading_rad = -snapshot.heading_deg * (kPi / 180.0f);
            const float cos_heading = std::cos(heading_rad);
            const float sin_heading = std::sin(heading_rad);

            transformed_x.reserve(snapshot.track_points.size());
            transformed_y.reserve(snapshot.track_points.size());
            pixel_points.reserve(snapshot.track_points.size());

            for (const TrackPoint &point : snapshot.track_points)
            {
                const float dx_m = static_cast<float>(
                    (point.longitude - center.longitude)
                    * 111320.0
                    * std::cos(center_lat_rad));
                const float dy_m = static_cast<float>(
                    (point.latitude - center.latitude) * 110540.0);

                float transformed_point_x = dx_m;
                float transformed_point_y = dy_m;

                if (mode == MapMode::FOLLOW_HEADING_UP)
                {
                    transformed_point_x = dx_m * cos_heading - dy_m * sin_heading;
                    transformed_point_y = dx_m * sin_heading + dy_m * cos_heading;
                }

                transformed_x.push_back(transformed_point_x);
                transformed_y.push_back(transformed_point_y);

                min_x = std::min(min_x, transformed_point_x);
                max_x = std::max(max_x, transformed_point_x);
                min_y = std::min(min_y, transformed_point_y);
                max_y = std::max(max_y, transformed_point_y);
            }

            const float span_x = std::max(max_x - min_x, 8.0f);
            const float span_y = std::max(max_y - min_y, 8.0f);
            const float plot_width =
                std::max(8.0f, static_cast<float>(map_canvas_width_) - 2.0f * margin);
            const float plot_height =
                std::max(8.0f, static_cast<float>(map_canvas_height_) - 2.0f * margin);

            for (size_t index = 0; index < transformed_x.size(); ++index)
            {
                const float normalized_x = (transformed_x[index] - min_x) / span_x;
                const float normalized_y = (max_y - transformed_y[index]) / span_y;
                const float raw_x = margin + normalized_x * plot_width;
                const float raw_y = margin + normalized_y * plot_height;
                const lv_coord_t point_x = static_cast<lv_coord_t>(
                    std::round(std::clamp(raw_x, 0.0f, max_pixel_x)));
                const lv_coord_t point_y = static_cast<lv_coord_t>(
                    std::round(std::clamp(raw_y, 0.0f, max_pixel_y)));
                pixel_points.push_back(lv_point_t{point_x, point_y});
            }

            if (pixel_points.size() >= 2)
            {
                lv_draw_line_dsc_t track_line_desc;
                lv_draw_line_dsc_init(&track_line_desc);
                track_line_desc.color = lv_color_black();
                track_line_desc.width = 2;
                track_line_desc.opa = LV_OPA_COVER;

                lv_canvas_draw_line(map_canvas_,
                                    pixel_points.data(),
                                    pixel_points.size(),
                                    &track_line_desc);

                lv_draw_rect_dsc_t breadcrumb_desc;
                lv_draw_rect_dsc_init(&breadcrumb_desc);
                breadcrumb_desc.bg_color = lv_color_black();
                breadcrumb_desc.bg_opa = LV_OPA_COVER;
                breadcrumb_desc.border_width = 0;

                for (size_t point_index = 0; point_index < pixel_points.size(); point_index += 8u)
                {
                    lv_canvas_draw_rect(map_canvas_,
                                        pixel_points[point_index].x - 1,
                                        pixel_points[point_index].y - 1,
                                        3,
                                        3,
                                        &breadcrumb_desc);
                }
            }

            if (!pixel_points.empty())
            {
                const lv_point_t current = pixel_points.back();
                lv_draw_rect_dsc_t marker_desc;
                lv_draw_rect_dsc_init(&marker_desc);
                marker_desc.bg_color = lv_color_black();
                marker_desc.bg_opa = LV_OPA_COVER;
                marker_desc.border_width = 0;

                lv_canvas_draw_rect(map_canvas_,
                                    current.x - 2,
                                    current.y - 2,
                                    5,
                                    5,
                                    &marker_desc);

                lv_draw_line_dsc_t heading_line_desc;
                lv_draw_line_dsc_init(&heading_line_desc);
                heading_line_desc.color = lv_color_black();
                heading_line_desc.width = 2;
                heading_line_desc.opa = LV_OPA_COVER;

                const int arrow_len = 12;
                int arrow_dx = 0;
                int arrow_dy = -arrow_len;

                if (mode != MapMode::FOLLOW_HEADING_UP && snapshot.heading_valid)
                {
                    const float map_heading_rad = snapshot.heading_deg * (kPi / 180.0f);
                    arrow_dx = (int)std::round(std::sin(map_heading_rad) * arrow_len);
                    arrow_dy = (int)std::round(-std::cos(map_heading_rad) * arrow_len);
                }

                const lv_point_t arrow[2] = {
                    {current.x, current.y},
                    {static_cast<lv_coord_t>(current.x + arrow_dx),
                     static_cast<lv_coord_t>(current.y + arrow_dy)},
                };

                lv_canvas_draw_line(map_canvas_, arrow, 2, &heading_line_desc);
            }
        }

        void renderMapCanvas(const UISnapshot &snapshot,
                             const MapMode mode)
        {
            if (map_canvas_ == nullptr)
            {
                return;
            }

            const Navigation::OfflineMapViewportResponse offline_view =
                queryOfflineMapViewport(snapshot, mode);

            lv_canvas_fill_bg(map_canvas_, lv_color_white(), LV_OPA_COVER);
            drawMapGrid();
            drawOfflineRoadOverlay(offline_view);
            drawMapScaleBar();

            if (mode != MapMode::GPS_LOST)
            {
                drawMapTrack(snapshot, mode);
            }
        }

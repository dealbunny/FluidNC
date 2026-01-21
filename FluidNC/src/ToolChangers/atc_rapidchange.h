// Copyright (c) 2024 -	Bart Dring
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "../Config.h"

#include "../Configuration/Configurable.h"

#include "../Channel.h"
#include "../Module.h"
#include "atc.h"
#include "../Machine/Macros.h"

namespace ATCs {
    class RapidChange_ATC : public ATC {
    public:
        RapidChange_ATC(const char* name) : ATC(name) {}

        RapidChange_ATC(const RapidChange_ATC&)            = delete;
        RapidChange_ATC(RapidChange_ATC&&)                 = delete;
        RapidChange_ATC& operator=(const RapidChange_ATC&) = delete;
        RapidChange_ATC& operator=(RapidChange_ATC&&)      = delete;

        virtual ~RapidChange_ATC() = default;

    private:
        // config items
        bool    _is_OK                   = false;
        uint8_t _prev_tool               = 0;  // TODO This could be a NV setting
        bool    _have_tool_setter_offset = false;

        void reset();

        float calculate_tool_pos(uint8_t axis, uint8_t tool_num, float ref_value);
        float get_manual_pos(uint8_t axis);
        struct StoredState {
            CoolantState coolant;
            Distance     distance;
            FeedRate     feed_rate_mode;
            Units        units;
        };

        enum SpinState { CW = 3, CCW = 4, STOP = 5 };
        StoredState stored_state;
        uint8_t _current_tool;
        float _tool_length_offset;
        
        void  spin_cw(int speed);
        void  spin_ccw(int speed);
        void  spin_stop();
        void  execute_linef(bool sync_after, const char* format, ...);
        void  rapid_to_tool_setter_xy();
        void  rapid_to_pocket_xy(uint32_t tool_num);
        void  rapid_to_z(float position);
        void  linear_to_z(float position, int feedrate);
        void  message_start(uint8_t new_tool);
        void  open_dust_cover(bool open);
        void  open_dust_cover_axis(bool open);
        void  open_dust_cover_output(bool open);
        void  load_tool(uint32_t tool_num);

        void  set_tlo();
        float get_current_tlo();
        float set_current_tlo(float tlo);

        void set_current_tool(uint8_t tool_num);

        void record_program_state();
        void restore_program_state();
        void set_tool_change_state();
        void unload_tool();
        void check_tool_is_unload();

        bool spindle_has_tool();

        Macro _macro;

    public:
        // tool pockets
        uint32_t _alignment = X_AXIS;
        uint32_t _direction = POSITIVE;
        int      _number_of_pockets;
        float _pocket_offset;

        // magazine references
        float _x_pocket_1;
        float _y_pocket_1;
        float _z_engage;
        float _z_traverse;
        float _z_safe_clearance;

        // speeds and feeds
        int _engage_feed_rate;
        int _load_rpm;
        int _unload_rpm;

        // enabled options
        bool _dust_cover_enabled = false;
        bool _tool_recognition_enabled = false;
        bool _tool_setter_enabled = false;

        // tool touch off
        float _set_tool_offset;
        int   _seek_feed_rate;
        int   _seek_retreat;
        int   _set_feed_rate;
        float _set_tool_max_travel;

        // tool setter references
        float _x_tool_setter;
        float _y_tool_setter;
        float _z_seek_start;
        float _z_safe_tool_setter;

        // dust cover
        uint32_t _dust_cover_axis = 3;
        float    _dust_cover_open_position;
        float _dust_cover_closed_position;
        bool  _dust_cover_use_output = false;
        Pin   _dust_cover_pin;

        // tool recognition
        float _z_tool_recognition_zone_1;
        float _z_tool_recognition_zone_2;
        Pin   _tool_recognition_pin;

        float _x_atc_manual;
        float _y_atc_manual;

        bool  _check_tool_unloaded = false;
        float _check_tool_unloaded_max_travel;
        float _check_tool_unloaded_distance;
        int   _check_tool_unloaded_seek_feedrate;

        

        enum dustCoverAxis { A_AXIS = 3, B_AXIS = 4, C_AXIS = 5 };

        enum direction { NEGATIVE = 0, POSITIVE };
        enum alignment { X_AXIS = 0, Y_AXIS = 1 };

        float get_touch_probe_pos(uint8_t axis);
        float get_tool_pos(uint8_t axis, uint8_t tool_num);
        bool  tool_has_pocket(uint8_t tool_num);

        void init() override;
        void probe_notification() override;
        bool tool_change(tool_t value, bool pre_select, bool set_tool) override;
        
        void validate() override {}

        void afterParse() override;

        void group(Configuration::HandlerBase& handler) override;
    };
}

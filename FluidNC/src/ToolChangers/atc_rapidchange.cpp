// Copyright (c) 2024 -	Bart Dring
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "atc_rapidchange.h"
#include "../Machine/MachineConfig.h"
#include <cstdio>
#include <iostream>

/*
  safe_z_mm: Set this to the mpos height you want the Z to travel around when tool changing. It is typically near the top so the longest tool can clear the work.
  change_mpos_mm: This is where the machine will go for the manual tool change. 

  ets_mpos_mm: The X and Y location are the XY center of the toolsetter. The Z is the lowest the Z should go before we fail due to missing bit.

  How do you tell FNC you already have a tool number installed before starting a job.

  How do you tell it you want to install a tool before a job.

  M6T0 from T<anything> -- Resets the offsets for a new job

  M6T<not 0> From T0 --  Moves to the change location and does nothing else. Assumes work zero needs to be set
  
  M6T<not 0> to T<anything> first time 
     -- Determines the TS offset
     -- Goes to toolchange location
     -- Set TLO
     -- Returns to position before command

  M6T<not 0> to T<anything> after first time
     -- Goes to toolchange location
     -- Set TLO
     -- Returns to position before command

  Posible New Persistant values (might want a save_ATC_values: config item. default false)
     -- TLO
     -- Tool number


tool_changer:
  safe_z_mpos_mm: -1.000000
  probe_seek_rate_mm_per_min: 800.000000
  probe_feed_rate_mm_per_min: 80.000000
  change_mpos_mm: 80.000 0.000 -1.000
  ets_mpos_mm: 5.000 -17.000 -40.000
*/

namespace ATCs {
    EnumItem directions[] = {
        { RapidChange_ATC::POSITIVE, "POSITIVE" },
        { RapidChange_ATC::NEGATIVE, "NEGATIVE" },
        EnumItem(RapidChange_ATC::POSITIVE)
    };
    EnumItem alignments[] = {
        { RapidChange_ATC::X_AXIS, "X_AXIS" },
        { RapidChange_ATC::Y_AXIS, "Y_AXIS" },
        EnumItem(RapidChange_ATC::X_AXIS)
    };
    // Dust cover control on open axis
    EnumItem dustCoverAxes[] = {
        { RapidChange_ATC::A_AXIS, "A_AXIS" },
        { RapidChange_ATC::B_AXIS, "B_AXIS" },
        { RapidChange_ATC::B_AXIS, "C_AXIS" },
        EnumItem(RapidChange_ATC::A_AXIS)
    };

    void RapidChange_ATC::init() {
        log_info("ATC:" << name());
    }

    void RapidChange_ATC::probe_notification() {}

    float RapidChange_ATC::calculate_tool_pos(uint8_t axis, uint8_t tool_num, float ref_value) {
        int multiplier = this->_direction == POSITIVE ? 1 : -1;
        if (axis == this->_alignment) {
            return ref_value + (tool_num - 1) * this->_pocket_offset * multiplier;
        } else {
            return ref_value;
        }
    }

    float RapidChange_ATC::get_manual_pos(uint8_t axis) {
        if (axis == X_AXIS) {
            return this->_x_tool_setter;
        } else {
            return this->_y_tool_setter;
        }
    }

    float RapidChange_ATC::get_touch_probe_pos(uint8_t axis) {
        if (axis == X_AXIS) {
            return this->_x_tool_setter;
        } else {
            return this->_y_tool_setter;
        }
    }

    float RapidChange_ATC::get_tool_pos(uint8_t axis, uint8_t tool_num) {
        if (!tool_has_pocket(tool_num)) {
            return get_manual_pos(axis);
        } else if (axis == X_AXIS) {        
            return calculate_tool_pos(axis, tool_num, this->_x_pocket_1);
        } else {
            return calculate_tool_pos(axis, tool_num, this->_y_pocket_1);
        }
    }

    bool RapidChange_ATC::tool_has_pocket(uint8_t tool_num) {
        return tool_num != 0 && tool_num <= this->_number_of_pockets;
    }

    void RapidChange_ATC::group(Configuration::HandlerBase& handler) {
        // magazine pockets
        handler.item("alignment", _alignment, alignments);
        handler.item("direction", _direction, directions);
        handler.item("number_of_pockets", _number_of_pockets);
        handler.item("pocket_offset", _pocket_offset);

        // magazine references
        handler.item("x_pocket_1", _x_pocket_1);
        handler.item("y_pocket_1", _y_pocket_1);
        handler.item("z_engage", _z_engage);
        handler.item("z_traverse", _z_traverse);
        handler.item("z_safe_clearance", _z_safe_clearance); 

        // speeds and feeds
        handler.item("engage_feed_rate", _engage_feed_rate);
        handler.item("load_rpm", _load_rpm);
        handler.item("unload_rpm", _unload_rpm);

        // enabled options
        handler.item("dust_cover_enabled", _dust_cover_enabled);
        handler.item("tool_recognition_enabled", _tool_recognition_enabled);
        handler.item("tool_setter_enabled", _tool_setter_enabled);

        // tool setter references
        handler.item("x_tool_setter", _x_tool_setter);
        handler.item("y_tool_setter", _y_tool_setter); 
        handler.item("z_seek_start", _z_seek_start);
        handler.item("z_safe_tool_setter", _z_safe_tool_setter);

        // tool touch off
        handler.item("set_tool_offset", _set_tool_offset);
        handler.item("seek_feed_rate", _seek_feed_rate);
        handler.item("seek_retreat", _seek_retreat);
        handler.item("set_feed_rate", _set_feed_rate);
        handler.item("set_tool_max_travel", _set_tool_max_travel);   

        // dust cover
        handler.item("dust_cover_axis", _dust_cover_axis, dustCoverAxes);
        handler.item("dust_cover_open_position", _dust_cover_open_position);
        handler.item("dust_cover_closed_position", _dust_cover_closed_position);
        handler.item("dust_cover_use_output", _dust_cover_use_output);
        handler.item("dust_cover_pin", _dust_cover_pin);

        // tool recognition
        handler.item("z_tool_recognition_zone_1", _z_tool_recognition_zone_1);
        handler.item("z_tool_recognition_zone_2", _z_tool_recognition_zone_2);
        handler.item("tool_recognition_pin", _tool_recognition_pin);

        handler.item("x_atc_manual", _x_atc_manual);
        handler.item("y_atc_manual", _y_atc_manual);
        
        handler.item("check_tool_unloaded", _check_tool_unloaded);
        handler.item("check_tool_unloaded_max_travel", _check_tool_unloaded_max_travel);
        handler.item("check_tool_unloaded_distance", _check_tool_unloaded_distance);
        handler.item("check_tool_unloaded_seek_feedrate", _check_tool_unloaded_seek_feedrate);
    }

    bool RapidChange_ATC::tool_change(uint8_t new_tool, bool pre_select, bool set_tool) {
        this->current_tool = pre_select;

        message_start(new_tool, pre_select, set_tool);
        protocol_buffer_synchronize(); 
        record_program_state();
        set_tool_change_state();
        unload_tool();
        load_tool(new_tool);
        //TODO
        // set_tlo();
        open_dust_cover(false);
        restore_program_state();

        // bool spindle_was_on = false;  // used to restore the spindle state
        // bool was_inch_mode  = false;  // allows use to restore inch mode if req'd

        // protocol_buffer_synchronize();  // wait for all motion to complete
        // _macro.erase();                 // clear previous gcode

        // // This is for M61. The ATC does nothing.
        // if (set_tool) {
        //     _prev_tool = new_tool;
        //     if (new_tool == 0) {
        //         reset();  // clear TLO
        //     }
        //     _macro.run(nullptr);
        //     return true;
        // }

        // // M6T0 is used to reset this ATC and allow us to start a new job
        // if (new_tool == 0) {
        //     _prev_tool = new_tool;
        //     move_to_safe_z();
        //     move_to_change_location();
        //     reset();
        //     _macro.run(nullptr);
        //     return true;
        // }

        // was_inch_mode = (gc_state.modal.units == Units::Inches);

        // if (was_inch_mode) {
        //     _macro.addf("G21");
        // }

        // try {
        //     if (_prev_tool == 0) {  // M6T<anything> from T0 is used for a manual change before zero'ing
        //         move_to_change_location();
        //         _macro.addf("G4P0 0.1");
        //         _macro.addf("G43.1Z0");
        //         _macro.addf("(MSG : Install tool #%d)", new_tool);
        //         if (was_inch_mode) {
        //             _macro.addf("G20");
        //         }
        //         _macro.run(nullptr);
        //         _prev_tool = new_tool;
        //         return true;
        //     }

        //     _prev_tool = new_tool;

        //     // save current location, so we can return after the tool change.
        //     _macro.addf("#<start_x >= #<_x>");
        //     _macro.addf("#<start_y >= #<_y>");
        //     _macro.addf("#<start_z >= #<_z>");

        //     move_to_safe_z();

        //     // turn off the spindle
        //     if (gc_state.modal.spindle != SpindleState::Disable) {
        //         spindle_was_on = true;
        //         _macro.addf("M5");
        //     }

        //     // if we have not determined the tool setter offset yet, we need to do that.
        //     if (!_have_tool_setter_offset) {
        //         move_over_toolsetter();
        //         ets_probe();
        //         _macro.addf("#<_ets_tool1_z>=[#5063]");  // save the value of the tool1 ETS Z
        //         _have_tool_setter_offset = true;
        //     }

        //     move_to_change_location();

        //     _macro.addf("G4P0 0.1");
        //     _macro.addf("(MSG: Install tool #%d then resume to continue)", new_tool);
        //     _macro.addf("M0");

        //     // probe the new tool
        //     move_to_safe_z();
        //     move_over_toolsetter();
        //     ets_probe();

        //     // TLO is simply the difference between the tool1 probe and the new tool probe.
        //     _macro.addf("#<_my_tlo_z >=[#5063 - #<_ets_tool1_z>]");
        //     _macro.addf("G43.1Z#<_my_tlo_z>");

        //     move_to_safe_z();

        //     // return to location before the tool change
        //     _macro.addf("G0X#<start_x>Y#<start_y>");
        //     _macro.addf("G0Z#<start_z>");

        //     if (spindle_was_on) {
        //         _macro.addf("M3");  // spindle should handle spinup delay
        //     }

        //     if (was_inch_mode) {
        //         _macro.addf("G20");
        //     }

        //     _macro.run(nullptr);

        //     return true;
        // } catch (...) { log_info("Exception caught"); }

        return false;
    }

    void RapidChange_ATC::message_start(uint8_t new_tool, bool pre_select, bool set_tool) {
        char tool_msg[20];
        sprintf(tool_msg, "CURRENT TOOL: %d", pre_select);
        log_info(tool_msg);
        sprintf(tool_msg, "SELECTED TOOL: %d", new_tool);
        log_info(tool_msg);
    }

    void RapidChange_ATC::record_program_state() {
        stored_state.coolant = gc_state.modal.coolant;
        stored_state.distance = gc_state.modal.distance;
        stored_state.feed_rate_mode = gc_state.modal.feed_rate;
        stored_state.units = gc_state.modal.units;
    
        // float* current_mpos = get_mpos();
        // origin_mpos[0] = current_mpos[X_AXIS];
        // origin_mpos[1] = current_mpos[Y_AXIS];
    }

    void RapidChange_ATC::execute_linef(bool sync_after, const char* format, ...) {
        char gc_line[30];
        va_list args;
        va_start(args, format);
        int length = vsprintf(gc_line, format, args); 
    
        // remove
        log_info(gc_line);   
    
        gc_line[length] = '\n';
        gc_line[length + 1] = '\0';
        va_end(args);
    
        gc_execute_line(gc_line);
    
        if (sync_after) {
            protocol_buffer_synchronize();
        }
    }

    void RapidChange_ATC::rapid_to_tool_setter_xy() {
        float x_pos = this->get_touch_probe_pos(X_AXIS);
        float y_pos = this->get_touch_probe_pos(Y_AXIS);
        this->execute_linef(true, "G53 G0 X%5.3f Y%5.3f", x_pos, y_pos);
    }
    
    void RapidChange_ATC::rapid_to_pocket_xy(uint32_t tool_num) {
        float x_pos = this->get_tool_pos(X_AXIS, tool_num);
        float y_pos = this->get_tool_pos(Y_AXIS, tool_num);
        this->execute_linef(true, "G53 G0 X%5.3f Y%5.3f", x_pos, y_pos);
    }

    void RapidChange_ATC::rapid_to_z(float position) {
        this->execute_linef(true, "G53 G0 Z%5.3f", position);
    }
    
    void RapidChange_ATC::linear_to_z(float position, int feedrate) {
        this->execute_linef(false, "G53 G1 Z%5.3f F%d", position, feedrate);
    }


    void RapidChange_ATC::open_dust_cover(bool open) {
        if (!this->_dust_cover_enabled) {
            return;
        } else if (this->_dust_cover_use_output) {
            open_dust_cover_output(open);
        } else {
            open_dust_cover_axis(open);
        }
    }
    
    void RapidChange_ATC::open_dust_cover_axis(bool open) {
        char letter;
        switch (this->_dust_cover_axis) {
            case RapidChange_ATC::RapidChange_ATC::B_AXIS:
                letter = 'B';
                break;
            case RapidChange_ATC::RapidChange_ATC::C_AXIS:
                letter = 'C';
                break;
            default:
                letter = 'A';
                break;
        }
        float position = open ? this->_dust_cover_open_position : this->_dust_cover_closed_position;
        this->execute_linef(true, "G53 G0 %c%5.3f", letter, position);
    }
    
    void RapidChange_ATC::open_dust_cover_output(bool open) {
        if (this->_dust_cover_pin.defined()) {
            this->_dust_cover_pin.synchronousWrite(open);
        }
    }

    void RapidChange_ATC::restore_program_state() {
        if (stored_state.coolant.Flood == 1) {
            this->execute_linef(false, "M8");
        } else if (stored_state.coolant.Mist == 1) {
            this->execute_linef(false, "M7");
        }
        // if (stored_state.distance == Distance::Incremental) {
        //     execute_linef(false, "G91");
        // }
        if (stored_state.feed_rate_mode == FeedRate::InverseTime) {
            this->execute_linef(false, "G93");
        }
        if (stored_state.units == Units::Inches) {
            this->execute_linef(true, "G20");
        }
    }

    void RapidChange_ATC::set_tool_change_state() {
        this->execute_linef(true, "M5 M9 G0 G21 G90 G94");
    }
    
    // void RapidChange_ATC::set_tlo() {
    //     // If the tool setter is disabled or if we don't have a tool, rise up and be done
    //     if (!this->_tool_setter_enabled || this->current_tool == 0) {
    //         rapid_to_z(this->_z_safe_clearance);
    //         return;
    //     }
    
    //     // Set the tool offset with a double probe, seek then set
    //     rapid_to_z(this->_z_safe_tool_setter);
    //     rapid_to_tool_setter_xy();
    //     rapid_to_z(this->_z_seek_start);
    //     execute_linef(true, "G38.2 G91 F%d Z%5.3f", this->_seek_feed_rate, -1 * this->_set_tool_max_travel);
    //     execute_linef(true, "G91 G0 Z%d", this->_seek_retreat);
    //     execute_linef(true, "G38.2 G91 F%d Z%5.3f", this->_set_feed_rate, -1 * (this->_seek_retreat + 2));
    
    //     float* m_pos = get_mpos();
    //     float m_pos_z = m_pos[Z_AXIS];
    //     float tlo = m_pos_z;
    
    //     Error err = set_current_tlo(tlo);
    //     char message[40];
    //     // sprintf(message, "Saved/Fetched TLO: %s", current_tlo->get()); // TODO
    //     log_info(message);
    
    //     execute_linef(false, "G43.1 Z%5.3f", tlo);
    
    //     //execute_linef(true, "G10 L20 P0 Z%5.3f", this->_set_tool_offset);
    //     execute_linef(true, "G90 G0");
    
    //     // And rise all the way because we are done
    //     rapid_to_z(this->_z_safe_clearance);
    // }
    
    void RapidChange_ATC::check_tool_is_unload() {
        // If the tool setter is disabled or if we don't have a tool, rise up and be done
        if (!this->_tool_setter_enabled || this->current_tool == 0) {
            rapid_to_z(this->_z_safe_clearance);
            return;
        }
    
        rapid_to_z(this->_z_safe_tool_setter);
        spin_stop();
        // Set the tool offset with a double probe, seek then set
        rapid_to_tool_setter_xy();
        rapid_to_z(this->_z_seek_start);
        execute_linef(true, "G38.2 G91 F%d Z%5.3f", this->_check_tool_unloaded_seek_feedrate, -1 * this->_check_tool_unloaded_max_travel);
        execute_linef(true, "G91 G0 Z%d", this->_seek_retreat);
    
        float* m_pos = get_mpos();
        float m_pos_z = m_pos[Z_AXIS];
        float tlo = m_pos_z;
        char message[40];
        sprintf(message, "Unload Pos: %.3f", tlo);
        log_info(message);
    
        if(tlo > this->_check_tool_unloaded_distance) {
            rapid_to_z(this->_z_safe_clearance);
            log_info("FAILED TO UNLOAD THE CURRENT TOOL.");
            log_info("PLEASE UNLOAD THE TOOL MANUALLY AND CYCLE START TO CONTINUE.");
            execute_linef(true, "M0");
        }
    
        // And rise all the way because we are done
        rapid_to_z(this->_z_safe_clearance);
        // rapid_to_pocket_xy(current_tool->get());
    }
    
     // TODO TLO

    float RapidChange_ATC::get_current_tlo() {
        return gc_state.tool_length_offset;
    }
    
    float RapidChange_ATC::set_current_tlo(float tlo) {
        gc_state.tool_length_offset = tlo;
        return gc_state.tool_length_offset;
    }
    
    void RapidChange_ATC::set_current_tool(uint8_t tool_num) {
        this->current_tool = tool_num;
    }
    
    void RapidChange_ATC::unload_tool() {
        rapid_to_z(this->_z_safe_clearance);
    
        // if we don't have a tool we're done
        if (this->current_tool == 0) {
            open_dust_cover(true);
            return;
        }
    
        // If the tool has a pocket, unload
        if (this->tool_has_pocket(this->current_tool)) {
    
            // Perform first attempt
            rapid_to_pocket_xy(this->current_tool);
            open_dust_cover(true);
            execute_linef(false, "G4 P0.5");
            rapid_to_z(this->_z_engage + 23);
            spin_ccw(this->_unload_rpm);
            linear_to_z(this->_z_engage, this->_engage_feed_rate);
    
            // Perform second attempt
            rapid_to_z(this->_z_engage + 23);
            linear_to_z(this->_z_engage + 48, 500);
            rapid_to_z(this->_z_engage + 23);
            linear_to_z(this->_z_engage, this->_engage_feed_rate);
    
            // Perform third attempt
            // rapid_to_z(this->_z_engage + 23);
            // linear_to_z(this->_z_engage + 48, 500);
            // rapid_to_z(this->_z_engage + 23);
            // linear_to_z(this->_z_engage, this->_engage_feed_rate);
    
            if (this->_check_tool_unloaded)
            {   
                check_tool_is_unload();
            }
            
            
    
            // If we're using tool recognition, handle it
            if (this->_tool_recognition_enabled) {
                rapid_to_z(this->_z_tool_recognition_zone_1);
    
                // If we have a tool, try unloading one more time
                if (spindle_has_tool()) {
                    rapid_to_z(this->_z_engage + 23);
                    linear_to_z(this->_z_engage, this->_engage_feed_rate);
                    rapid_to_z(this->_z_tool_recognition_zone_1);
                }
    
                // Whether successful or not, we're done trying
                spin_stop();
    
                // If we have a tool at this point, rise and pause for manual unloading
    
                if (spindle_has_tool()) {
                    rapid_to_z(this->_z_safe_clearance);
                    log_info("FAILED TO UNLOAD THE CURRENT TOOL.");
                    log_info("PLEASE UNLOAD THE TOOL MANUALLY AND CYCLE START TO CONTINUE.");
                    execute_linef(true, "M0");
    
                // Otherwise, get ready to unload
                } else {
                    rapid_to_z(this->_z_traverse);
                }
    
            // If we're not using tool recognition, go straight to traverse height for loading    
            } else {
                rapid_to_z(this->_z_traverse);
                spin_stop();
            }
    
        // If the tool doesn't have a pocket, let's pause for manual removal
        } else {  
            open_dust_cover(true);
            log_info("CURRENT TOOL DOES NOT HAVE AN ASSIGNED POCKET.");
            log_info("PLEASE UNLOAD THE TOOL MANUALLY AND CYCLE START TO CONTINUE.");
            execute_linef(true, "G53 G0 X%5.3f Y%5.3f", this->_x_atc_manual, this->_y_atc_manual);
            execute_linef(true, "M0");
        }
    
        // The tool has been removed, set current tool to 0
        set_current_tool(0);
    }
    
    void RapidChange_ATC::spin_cw(int speed) {
        this->execute_linef(false, "M3 S%d", speed);
        execute_linef(true, "G4 P1");
    }
    
    void RapidChange_ATC::spin_ccw(int speed) {
        this->execute_linef(false, "M4 S%d", speed);
        this->execute_linef(true, "G4 P1");
    }
    
    void RapidChange_ATC::spin_stop() {
        this->execute_linef(false, "M5");
    }
    
    void RapidChange_ATC::load_tool(uint32_t tool_num) {
        // If loading tool 0, we're done
        if (tool_num == 0) {
            return;
        }
    
        // If selected tool has a pocket, perform automatic pick up
        if (this->tool_has_pocket(tool_num)) {
            rapid_to_pocket_xy(tool_num);
            rapid_to_z(this->_z_engage + 23);
            spin_cw(this->_load_rpm);
            linear_to_z(this->_z_engage, this->_engage_feed_rate);
            rapid_to_z(this->_z_engage + 12);
            linear_to_z(this->_z_engage, this->_engage_feed_rate);
    
            // If we're using tool recognition, let's handle it
            if (this->_tool_recognition_enabled) {
                rapid_to_z(this->_z_tool_recognition_zone_1);
                spin_stop();
    
                // If we don't have a tool rise and pause for a manual load
                if (!spindle_has_tool()) {
                    rapid_to_z(this->_z_safe_clearance);
                    log_info("FAILED TO LOAD THE SELECTED TOOL.");
                    log_info("PLEASE LOAD THE TOOL MANUALLY AND CYCLE START TO CONTINUE.");
                    execute_linef(true, "M0");
    
                // Otherwise we have a tool and can perform the next check
                } else {
                    rapid_to_z(this->_z_tool_recognition_zone_2);
    
                    // If we show to have a tool here, we cross-threaded and need to manually load
                    if (spindle_has_tool()) {
                        rapid_to_z(this->_z_safe_clearance);
                        log_info("FAILED TO PROPERLY THREAD THE SELECTED TOOL.");
                        log_info("PLEASE RELOAD THE TOOL MANUALLY AND CYCLE START TO CONTINUE.");
                        execute_linef(true, "M0");
                    } // Otherwise all went well
                }
    
            // Otherwise we're not using tool recognition so let's get ready to set the tool offset
            } else {
                rapid_to_z(this->_z_traverse);
                spin_stop();
            }
    
        // Otherwise, there is no pocket so let's rise and pause to load manually
        } else {
            rapid_to_z(this->_z_safe_clearance);
            log_info("SELECTED TOOL DOES NOT HAVE AN ASSIGNED POCKET.");
            log_info("PLEASE LOAD THE SELECTED TOOL AND PRESS CYCLE START TO CONTINUE.");
            execute_linef(true, "G53 G0 X%5.3f Y%5.3f", this->_x_atc_manual, this->_y_atc_manual);
            execute_linef(true, "M0");
        }
    
        // We've loaded our tool
        set_current_tool(tool_num);
    }
    
    bool RapidChange_ATC::spindle_has_tool() {
        return !this->_tool_recognition_pin.read();
    }

    // void RapidChange_ATC::reset() {
    //     _is_OK                   = true;
    //     _have_tool_setter_offset = false;
    //     _prev_tool               = gc_state.selected_tool;  // Double check this
    //     _macro.addf("G43.1Z0");                    // reset the TLO to 0
    //     _macro.addf("(MSG: TLO Z reset to 0)");    //
    // }

    // void RapidChange_ATC::move_to_change_location() {
    //     move_to_safe_z();
    //     _macro.addf("G53G0X%0.3fY%0.3fZ%0.3f", _change_mpos[0], _change_mpos[1], _change_mpos[2]);
    // }

    // void RapidChange_ATC::move_to_safe_z() {
    //     _macro.addf("G53G0Z%0.3f", _safe_z);
    // }

    // void RapidChange_ATC::move_over_toolsetter() {
    //     move_to_safe_z();
    //     _macro.addf("G53G0X%0.3fY%0.3f", _ets_mpos[0], _ets_mpos[1]);
    // }

    // void RapidChange_ATC::ets_probe() {
    //     _macro.addf("G53G0Z #</ atc_manual / ets_rapid_z_mpos_mm>");  // rapid down

    //     // do a fast probe if there is a seek that is faster than feed
    //     if (_probe_seek_rate > _probe_feed_rate) {
    //         _macro.addf("G53 G38.2 Z%0.3f F%0.3f", _ets_mpos[2], _probe_seek_rate);
    //         _macro.addf("G0Z[#<_z> + 5]");  // retract befor next probe
    //     }

    //     // do the feed rate probe
    //     _macro.addf("G53 G38.2 Z%0.3f F%0.3f", _ets_mpos[2], _probe_feed_rate);
    // }

    void RapidChange_ATC::afterParse() {
        this->_dust_cover_pin.setAttr(Pin::Attr::Output);
        this->_tool_recognition_pin.setAttr(Pin::Attr::Input);
    }

    namespace {
        ATCFactory::InstanceBuilder<RapidChange_ATC> registration("atc_rapidchange");
    }
}

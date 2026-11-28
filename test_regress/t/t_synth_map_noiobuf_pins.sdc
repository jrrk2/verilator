# DESCRIPTION: Verilator: SDC constraints for t_synth_map_noiobuf_pins
#
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: CC0-1.0

# a block's constraints: its clock has a pin, its other ports none
create_clock -period 5.0 -name clk [get_ports {clk}]
set_property PACKAGE_PIN E19 [get_ports {clk}]

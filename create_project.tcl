# =============================================================================
# Script      : create_project.tcl
# Description : Create Vivado 2022.1 project for I2C Master Core (Zybo Z7-10)
# Usage       : vivado -mode batch -source C:/dev/i2c/create_project.tcl
# =============================================================================

create_project i2c C:/dev/i2c -part xc7z010clg400-1 -force
set_property board_part digilentinc.com:zybo-z7-10:part0:1.2 [current_project]

# Add RTL sources
add_files -norecurse [list \
    C:/dev/i2c/rtl/i2c_clk_gen.v \
]

# Add Simulation testbench
add_files -fileset sim_1 -norecurse [list \
    C:/dev/i2c/sim/tb_i2c_clk_gen.v \
]

# Set top modules
set_property top i2c_clk_gen [current_fileset]
set_property top tb_i2c_clk_gen [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "=== Vivado project C:/dev/i2c/i2c.xpr created successfully ==="
close_project

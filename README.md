MazeRunner is a SystemVerilog-based autonomous robot design that navigates a maze using sensor feedback, FSM-based decision logic, and closed-loop motor control. 

Top-Level: 
- MazeRunner.sv – Integrates all systems
Control & Navigation: 
- maze_solve.sv – high-level FSM for maze traversal decisions (used as maze traversal logic after Maze Solve bluetooth cmd)
- cmd_proc.sv – unit which processes commands from the bluetooth UART
- navigate.sv – handles movement execution and heading control
Control Systems: 
- PID.sv – adjusts motor speeds based on heading error
- MtrDrv.sv – generates PWM signals for motor control
Sensor Interfaces: 
- inert_intf.sv – SPI interface to gyro sensor
- sensor_intf.sv – IR-based wall detection (provided)
- IR_math.sv – processes IR signals to detect openings
Communication:
- UART_wrapper.sv, UART.sv – command/response interface from bluetooth
Supporting Modules:
- piezo_drv.sv, reset_synch.sv, etc.

Key Features
- Autonomous maze-solving using FSM-based decision logic
- Real-time heading correction via PID control
- Sensor fusion using gyro (SPI) and IR inputs
- Modular hardware design for synthesis and reuse
- Full-system verification using simulation and physics models
- Post-synthesis validation with gate-level netlist
- Gyro provides heading 
- IR sensors detect walls and openings
- Hall sensor detects maze completion

Decision Logic
- cmd_proc can take commands to move and change heading
- cmd_proc can also take a command to solve, which turns control over to maze_solve
- maze_solve solves the puzzle either using left or right affinity, depending on cmd

Simulated using ModelSim
Includes:
- Unit-level testbenches
- Full-system testbench (MazeRunner_tb, RunnerPhysics)
Post-synthesis simulation performed on generated netlist
Finally, compiled to FPGA using Quartus and ran on real Maze Runner robot

Note: This was the final project for a University Digital System Design course. Some files were provided, and these are marked as such. 

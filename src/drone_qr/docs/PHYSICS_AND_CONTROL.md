# Physics and control

Gravity applies `F=ma` downward; hover occurs when upward thrust equals `mg`. Position error is converted into a velocity setpoint by `v=Kp e + Ki∫e dt + Kd de/dt`. `pid_controller.PID` bounds the integral, filters the derivative, and saturates output; `SlewLimiter` bounds acceleration. The outer loop therefore commands velocity to the Gazebo multicopter interface while Gazebo integrates acceleration, velocity, and position. A real vehicle's inner attitude/thrust loop is represented by the simulator plugin, not duplicated in Python.

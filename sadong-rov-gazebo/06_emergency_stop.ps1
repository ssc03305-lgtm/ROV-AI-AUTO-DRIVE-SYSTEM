$ErrorActionPreference='Stop'
Write-Host 'FIRST stop the waypoint controller with Ctrl+C. Then send zero thrust.'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'rov_thruster_pid_v059.py') --mode stop
Write-Host 'Thrust zero requested. Pause the Gazebo simulation to guarantee no further movement.'

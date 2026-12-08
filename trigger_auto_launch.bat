@echo off
setlocal
echo Triggering Daloft Autonomous Takeoff, Rover Tracking, and Deck Landing...
powershell -NoProfile -Command "try { $r = Invoke-RestMethod -Method Post -Uri 'http://127.0.0.1:8080/api/mission' -Headers @{'X-Daloft-Token'='daloft_aero'} -ContentType 'application/json' -Body '{\"action\":\"auto_launch\"}'; Write-Host ('Result: ' + ($r | ConvertTo-Json -Compress)) } catch { Write-Host ('Error: ' + $_.Exception.Message) }"
echo Watch the drone take off, follow the rover, and land in the Gazebo 3D window!
pause
endlocal

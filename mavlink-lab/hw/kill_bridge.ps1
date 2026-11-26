# Stop any bench bridge / serial tool holding the COM ports (python.exe or python3.x.exe from WindowsApps)
Get-CimInstance Win32_Process |
  Where-Object { $_.Name -like 'python*' -and ($_.CommandLine -like '*bridge.py*' -or $_.CommandLine -like '*pcr_burst.py*' -or $_.CommandLine -like '*burst_sweep.py*' -or $_.CommandLine -like '*switch_stress.py*') } |
  ForEach-Object { Stop-Process -Id $_.ProcessId -Force; "stopped $($_.ProcessId) $($_.Name)" }

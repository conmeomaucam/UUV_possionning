# test_5pha_scenarios.ps1
# Tinh toan quy dao 5 pha (Chu S mat nuoc + 2 Cai Bua z=6m + Lan sau dung tron 5000m)

function Get-Full-Scenario($name, [double[]]$deep_x, [double[]]$deep_y, [double[]]$deep_z, [double]$end_x) {
    # Pha 1 & Pha 2 exit point
    $p_prev = @(0.0, 630.0, 6.0)
    $p_wp24 = @(10.0, 685.0, 15.0)
    
    $dx = $p_wp24[0] - $p_prev[0]
    $dy = $p_wp24[1] - $p_prev[1]
    $dz = $p_wp24[2] - $p_prev[2]
    $d_accum = [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
    
    $p_last = $p_wp24
    for ($i = 0; $i -lt $deep_x.Length; $i++) {
        $dx = $deep_x[$i] - $p_last[0]
        $dy = $deep_y[$i] - $p_last[1]
        $dz = $deep_z[$i] - $p_last[2]
        $d_accum += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
        $p_last = @($deep_x[$i], $deep_y[$i], $deep_z[$i])
    }
    
    $rem = 5000.0 - $d_accum
    $dx_last = $end_x - $p_last[0]
    $dz_last = 0.0 - $p_last[2]
    $dy_last = [Math]::Sqrt($rem*$rem - $dx_last*$dx_last - $dz_last*$dz_last)
    $y_end = [Math]::Round($p_last[1] + $dy_last, 1)
    
    # Check total dive
    $all_x = @($p_prev[0], $p_wp24[0]) + $deep_x + @($end_x)
    $all_y = @($p_prev[1], $p_wp24[1]) + $deep_y + @($y_end)
    $all_z = @($p_prev[2], $p_wp24[2]) + $deep_z + @(0.0)
    
    $check_dive = 0.0
    for ($i = 0; $i -lt ($all_x.Length - 1); $i++) {
        $dx = $all_x[$i+1] - $all_x[$i]
        $dy = $all_y[$i+1] - $all_y[$i]
        $dz = $all_z[$i+1] - $all_z[$i]
        $check_dive += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
    }
    
    Write-Host "$name :"
    Write-Host "  - Toa do cuoi WP dich: [$end_x, $y_end, 0.0]"
    Write-Host "  - Do dai chieu sau lan ngam: $([Math]::Round($check_dive, 2)) m (Dung tron $([Math]::Round($check_dive/1000, 3)) km)"
    return $y_end
}

Write-Host "=== QUY DAO CHU S MAT NUOC + 2 CAI BUA (z=6m) + LAN SAU 5000.00 M ==="

# KB 2: Bien thien van toc
$kb2 = Get-Full-Scenario "KB2" @(20.0, -20.0, 30.0, -10.0) @(1600.0, 2600.0, 3600.0, 4600.0) @(40.0, 40.0, 25.0, 25.0) 10.0

# KB 3: Zig-zag 3D
$kb3 = Get-Full-Scenario "KB3" @(-60.0, 80.0, -70.0, 90.0, -50.0, 60.0) @(1300.0, 1900.0, 2600.0, 3400.0, 4200.0, 4900.0) @(20.0, 65.0, 40.0, 80.0, 50.0, 30.0) 0.0

# KB 4: Hai luu manh 0.7 m/s
$kb4 = Get-Full-Scenario "KB4" @(30.0, -40.0, 50.0, -20.0) @(1600.0, 2700.0, 3800.0, 4750.0) @(50.0, 50.0, 30.0, 30.0) 15.0

# KB 5: Bien dong 1.5x, rot DVL 5%
$kb5 = Get-Full-Scenario "KB5" @(15.0, -25.0, 30.0, -15.0) @(1550.0, 2650.0, 3750.0, 4750.0) @(45.0, 45.0, 25.0, 25.0) 0.0


# tinh_toan_5km_chuan.ps1
$calib_x = @(0.0, 0.0, -30.0, 30.0, 40.0, -30.0, 0.0)
$calib_y = @(0.0, 120.0, 270.0, 420.0, 180.0, 570.0, 720.0)
$calib_z = @(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# Chieu dai mat nuoc WP1..WP7
$d_surf = 0.0
for ($i = 0; $i -lt 6; $i++) {
    $dx = $calib_x[$i+1] - $calib_x[$i]
    $dy = $calib_y[$i+1] - $calib_y[$i]
    $dz = $calib_z[$i+1] - $calib_z[$i]
    $d_surf += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
}

function Calibrate-Track($name, [double[]]$mid_x, [double[]]$mid_y, [double[]]$mid_z, [double]$end_x, [double]$end_z) {
    # Bat dau tu WP7: (0, 720, 0)
    $cur_x = 0.0; $cur_y = 720.0; $cur_z = 0.0
    $d_accum = 0.0
    for ($i = 0; $i -lt $mid_x.Length; $i++) {
        $dx = $mid_x[$i] - $cur_x
        $dy = $mid_y[$i] - $cur_y
        $dz = $mid_z[$i] - $cur_z
        $d_accum += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
        $cur_x = $mid_x[$i]
        $cur_y = $mid_y[$i]
        $cur_z = $mid_z[$i]
    }
    $rem = 5000.0 - $d_accum
    $dx_last = $end_x - $cur_x
    $dz_last = $end_z - $cur_z
    $dy_last = [Math]::Sqrt($rem*$rem - $dx_last*$dx_last - $dz_last*$dz_last)
    $end_y = [Math]::Round($cur_y + $dy_last, 1)

    # Kiem tra lai tong do dai lan ngam
    $all_x = @(0.0) + $mid_x + @($end_x)
    $all_y = @(720.0) + $mid_y + @($end_y)
    $all_z = @(0.0) + $mid_z + @($end_z)
    
    $check_dive = 0.0
    for ($i = 0; $i -lt ($all_x.Length - 1); $i++) {
        $dx = $all_x[$i+1] - $all_x[$i]
        $dy = $all_y[$i+1] - $all_y[$i]
        $dz = $all_z[$i+1] - $all_z[$i]
        $check_dive += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
    }

    Write-Host "$name :"
    Write-Host "  - Toa do cuoi WP dich: [$end_x, $end_y, $end_z]"
    Write-Host "  - Do dai lan ngam: $([Math]::Round($check_dive, 2)) m (Dung tron $([Math]::Round($check_dive/1000, 3)) km)"
    Write-Host "  - Tong toan trinh : $([Math]::Round($d_surf + $check_dive, 2)) m ($([Math]::Round(($d_surf + $check_dive)/1000, 3)) km)"
    return $end_y
}

Write-Host "=== THIET KE QUY DAO DUNG TRON 5000.00 M LAN NGAM CHO 4 KICH BAN ==="
Write-Host "Chieu dai mat nuoc WP1..WP7: $([Math]::Round($d_surf, 2)) m"

# KB 2: Bien thien van toc
$kb2_y_end = Calibrate-Track "KB2" @(20.0, -20.0, 30.0, -10.0) @(1400.0, 2500.0, 3600.0, 4700.0) @(40.0, 40.0, 25.0, 25.0) 10.0 0.0

# KB 3: Zig-zag 3D
$kb3_y_end = Calibrate-Track "KB3" @(-60.0, 80.0, -70.0, 90.0, -50.0, 60.0) @(1100.0, 1700.0, 2400.0, 3200.0, 4000.0, 4900.0) @(20.0, 65.0, 40.0, 80.0, 50.0, 30.0) 0.0 0.0

# KB 4: Hai luu manh & bu dong
$kb4_y_end = Calibrate-Track "KB4" @(30.0, -40.0, 50.0, -20.0) @(1450.0, 2600.0, 3750.0, 4850.0) @(50.0, 50.0, 30.0, 30.0) 15.0 0.0

# KB 5: Bien dong & nhiet 1.5x, rot goi DVL 5%
$kb5_y_end = Calibrate-Track "KB5" @(15.0, -25.0, 30.0, -15.0) @(1400.0, 2550.0, 3700.0, 4800.0) @(45.0, 45.0, 25.0, 25.0) 0.0 0.0


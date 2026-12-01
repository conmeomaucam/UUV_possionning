# tinh_quang_duong.ps1
# Tinh toan quang duong chi tiet cho tung kich ban
$calib_x = @(0.0, 0.0, -30.0, 30.0, 40.0, -30.0, 0.0)
$calib_y = @(0.0, 120.0, 270.0, 420.0, 180.0, 570.0, 720.0)
$calib_z = @(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# Tinh chieu dai doan mat nuoc WP1..WP7
$d_surface = 0.0
for ($i=0; $i -lt ($calib_x.Count - 1); $i++) {
    $dx = $calib_x[$i+1] - $calib_x[$i]
    $dy = $calib_y[$i+1] - $calib_y[$i]
    $dz = $calib_z[$i+1] - $calib_z[$i]
    $d_surface += [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
}

function Tinh-Quang-Duong([double[]]$sub_x, [double[]]$sub_y, [double[]]$sub_z) {
    $x = $calib_x + $sub_x
    $y = $calib_y + $sub_y
    $z = $calib_z + $sub_z
    
    $total = 0.0
    $dive = 0.0
    for ($i=0; $i -lt ($x.Count - 1); $i++) {
        $dx = $x[$i+1] - $x[$i]
        $dy = $y[$i+1] - $y[$i]
        $dz = $z[$i+1] - $z[$i]
        $seg = [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
        $total += $seg
        if ($i -ge 6) {
            $dive += $seg
        }
    }
    return [PSCustomObject]@{
        Total_m  = [Math]::Round($total, 1)
        Total_km = [Math]::Round($total / 1000.0, 3)
        Dive_m   = [Math]::Round($dive, 1)
        Dive_km  = [Math]::Round($dive / 1000.0, 3)
    }
}

$kb2 = Tinh-Quang-Duong @(20.0, -20.0, 30.0, -10.0, 10.0) @(1400.0, 2500.0, 3600.0, 4700.0, 5715.3) @(40.0, 40.0, 25.0, 25.0, 0.0)
$kb3 = Tinh-Quang-Duong @(-60.0, 80.0, -70.0, 90.0, -50.0, 60.0, 0.0) @(1100.0, 1700.0, 2400.0, 3200.0, 4000.0, 4900.0, 5641.2) @(20.0, 65.0, 40.0, 80.0, 50.0, 30.0, 0.0)
$kb4 = Tinh-Quang-Duong @(30.0, -40.0, 50.0, -20.0, 15.0) @(1450.0, 2600.0, 3750.0, 4850.0, 5708.4) @(50.0, 50.0, 30.0, 30.0, 0.0)
$kb5 = Tinh-Quang-Duong @(15.0, -25.0, 30.0, -15.0, 0.0) @(1400.0, 2550.0, 3700.0, 4800.0, 5714.8) @(45.0, 45.0, 25.0, 25.0, 0.0)

Write-Output "Giai doan Calib Mat Nuoc (WP1..WP7): $([Math]::Round($d_surface, 1)) m ($([Math]::Round($d_surface/1000, 3)) km)"
Write-Output "KB2: Tong = $($kb2.Total_m) m ($($kb2.Total_km) km) | Lan ngam = $($kb2.Dive_m) m ($($kb2.Dive_km) km)"
Write-Output "KB3: Tong = $($kb3.Total_m) m ($($kb3.Total_km) km) | Lan ngam = $($kb3.Dive_m) m ($($kb3.Dive_km) km)"
Write-Output "KB4: Tong = $($kb4.Total_m) m ($($kb4.Total_km) km) | Lan ngam = $($kb4.Dive_m) m ($($kb4.Dive_km) km)"
Write-Output "KB5: Tong = $($kb5.Total_m) m ($($kb5.Total_km) km) | Lan ngam = $($kb5.Dive_m) m ($($kb5.Dive_km) km)"

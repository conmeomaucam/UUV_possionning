# tao_figure_simulink_remus100_esekf.ps1
# Tạo Figure Sơ đồ khối Simulink remus100_esekf_integrated.slx chuẩn trực quan
# Thể hiện chính xác 100% các cổng Inport, Outport, biến ước lượng của ES-EKF và tuyến phản hồi khép vòng

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Drawing

function Build-SimulinkFigure([bool]$isDark, [string]$jpgPath, [string]$pngPath) {
    $w = 1650
    $h = 960

    $bmp = [System.Drawing.Bitmap]::new($w, $h)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

    if ($isDark) {
        $cBg        = [System.Drawing.Color]::FromArgb(26, 27, 30)       # Nền canvas Simulink tối
        $cGrid      = [System.Drawing.Color]::FromArgb(36, 38, 44)
        $cBlockBg   = [System.Drawing.Color]::FromArgb(42, 45, 52)       # Khối subsystem
        $cBlockBdr  = [System.Drawing.Color]::FromArgb(90, 95, 110)
        $cEskfBg    = [System.Drawing.Color]::FromArgb(40, 52, 68)       # Khối ES-EKF nổi bật
        $cEskfBdr   = [System.Drawing.Color]::FromArgb(0, 180, 216)
        $cPlantBg   = [System.Drawing.Color]::FromArgb(44, 52, 44)       # Khối Plant xanh lá trầm
        $cPlantBdr  = [System.Drawing.Color]::FromArgb(70, 160, 90)
        $cCtrlBg    = [System.Drawing.Color]::FromArgb(52, 44, 52)       # Khối Control tím trầm
        $cCtrlBdr   = [System.Drawing.Color]::FromArgb(180, 90, 180)
        $cTextTitle = [System.Drawing.Color]::FromArgb(250, 252, 255)
        $cTextBody  = [System.Drawing.Color]::FromArgb(220, 225, 235)
        $cTextPort  = [System.Drawing.Color]::FromArgb(160, 165, 180)
        $cLine      = [System.Drawing.Color]::FromArgb(140, 145, 160)
        $cLineFeed  = [System.Drawing.Color]::FromArgb(0, 180, 216)
        $cLabelBg   = [System.Drawing.Color]::FromArgb(26, 27, 30)
        $cSinkBg    = [System.Drawing.Color]::FromArgb(35, 36, 40)
    } else {
        $cBg        = [System.Drawing.Color]::FromArgb(250, 252, 255)    # Nền trắng Simulink
        $cGrid      = [System.Drawing.Color]::FromArgb(238, 242, 248)
        $cBlockBg   = [System.Drawing.Color]::White
        $cBlockBdr  = [System.Drawing.Color]::FromArgb(80, 90, 105)
        $cEskfBg    = [System.Drawing.Color]::FromArgb(240, 248, 255)    # Xanh dương nhạt
        $cEskfBdr   = [System.Drawing.Color]::FromArgb(0, 120, 215)
        $cPlantBg   = [System.Drawing.Color]::FromArgb(242, 252, 244)    # Xanh lá nhạt
        $cPlantBdr  = [System.Drawing.Color]::FromArgb(40, 140, 60)
        $cCtrlBg    = [System.Drawing.Color]::FromArgb(252, 244, 252)    # Tím nhạt
        $cCtrlBdr   = [System.Drawing.Color]::FromArgb(140, 60, 140)
        $cTextTitle = [System.Drawing.Color]::FromArgb(15, 20, 30)
        $cTextBody  = [System.Drawing.Color]::FromArgb(30, 35, 45)
        $cTextPort  = [System.Drawing.Color]::FromArgb(90, 100, 115)
        $cLine      = [System.Drawing.Color]::FromArgb(60, 70, 85)
        $cLineFeed  = [System.Drawing.Color]::FromArgb(0, 120, 215)
        $cLabelBg   = [System.Drawing.Color]::White
        $cSinkBg    = [System.Drawing.Color]::FromArgb(245, 246, 250)
    }

    $brushBg      = [System.Drawing.SolidBrush]::new($cBg)
    $brushBlock   = [System.Drawing.SolidBrush]::new($cBlockBg)
    $brushEskf    = [System.Drawing.SolidBrush]::new($cEskfBg)
    $brushPlant   = [System.Drawing.SolidBrush]::new($cPlantBg)
    $brushCtrl    = [System.Drawing.SolidBrush]::new($cCtrlBg)
    $brushSink    = [System.Drawing.SolidBrush]::new($cSinkBg)
    $brushTitle   = [System.Drawing.SolidBrush]::new($cTextTitle)
    $brushBody    = [System.Drawing.SolidBrush]::new($cTextBody)
    $brushPort    = [System.Drawing.SolidBrush]::new($cTextPort)
    $brushLabelBg = [System.Drawing.SolidBrush]::new($cLabelBg)

    $penGrid      = [System.Drawing.Pen]::new($cGrid, 1.0)
    $penBlock     = [System.Drawing.Pen]::new($cBlockBdr, 1.8)
    $penEskf      = [System.Drawing.Pen]::new($cEskfBdr, 2.4)
    $penPlant     = [System.Drawing.Pen]::new($cPlantBdr, 2.0)
    $penCtrl      = [System.Drawing.Pen]::new($cCtrlBdr, 2.0)

    # Tô nền & Lưới mờ Simulink
    $g.FillRectangle($brushBg, 0, 0, $w, $h)
    for ($gx = 0; $gx -lt $w; $gx += 40) {
        $g.DrawLine($penGrid, [float]$gx, [float]0, [float]$gx, [float]$h)
    }
    for ($gy = 0; $gy -lt $h; $gy += 40) {
        $g.DrawLine($penGrid, [float]0, [float]$gy, [float]$w, [float]$gy)
    }

    # Fonts
    $fontHeader     = [System.Drawing.Font]::new("Segoe UI", 15.0, [System.Drawing.FontStyle]::Bold)
    $fontSubHeader  = [System.Drawing.Font]::new("Segoe UI", 9.8,  [System.Drawing.FontStyle]::Regular)
    $fontBlockTitle = [System.Drawing.Font]::new("Segoe UI", 11.0, [System.Drawing.FontStyle]::Bold)
    $fontBlockSub   = [System.Drawing.Font]::new("Segoe UI", 8.8,  [System.Drawing.FontStyle]::Regular)
    $fontPort       = [System.Drawing.Font]::new("Segoe UI", 8.8,  [System.Drawing.FontStyle]::Bold)
    $fontSignal     = [System.Drawing.Font]::new("Segoe UI", 9.0,  [System.Drawing.FontStyle]::Bold)
    $fontSignalSub  = [System.Drawing.Font]::new("Segoe UI", 8.2,  [System.Drawing.FontStyle]::Regular)
    $fontBody       = [System.Drawing.Font]::new("Segoe UI", 9.5,  [System.Drawing.FontStyle]::Regular)
    $fontSink       = [System.Drawing.Font]::new("Courier New", 8.8, [System.Drawing.FontStyle]::Bold)

    $fmtC = [System.Drawing.StringFormat]::new()
    $fmtC.Alignment = [System.Drawing.StringAlignment]::Center
    $fmtC.LineAlignment = [System.Drawing.StringAlignment]::Center

    $fmtL = [System.Drawing.StringFormat]::new()
    $fmtL.Alignment = [System.Drawing.StringAlignment]::Near
    $fmtL.LineAlignment = [System.Drawing.StringAlignment]::Center

    $fmtR = [System.Drawing.StringFormat]::new()
    $fmtR.Alignment = [System.Drawing.StringAlignment]::Far
    $fmtR.LineAlignment = [System.Drawing.StringAlignment]::Center

    # BANNER TIÊU ĐỀ SIMULINK
    $titleStr = "MÔ HÌNH SIMULINK TÍCH HỢP VÒNG KÍN: REMUS 100 + BỘ ĐỊNH VỊ ES-EKF 19 TRẠNG THÁI (100 Hz)"
    $g.DrawString($titleStr, $fontHeader, $brushTitle, [float]($w/2), [float]35, $fmtC)
    $subTitleStr = "Model: TEST/remus100_esekf_integrated.slx | Solver: Fixed-step Runge-Kutta (ode4, h = 0.01s)"
    $g.DrawString($subTitleStr, $fontSubHeader, $brushPort, [float]($w/2), [float]65, $fmtC)

    # Hàm vẽ Khối Simulink chuẩn (Subsystem)
    function Draw-SimBlock($x, $y, $bw, $bh, $name, $subName, $inports, $outports, $bFill, $pBdr) {
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = 6; $d = $rad * 2
        $path.AddArc([float]$x, [float]$y, [float]$d, [float]$d, 180, 90)
        $path.AddArc([float]($x + $bw - $d), [float]$y, [float]$d, [float]$d, 270, 90)
        $path.AddArc([float]($x + $bw - $d), [float]($y + $bh - $d), [float]$d, [float]$d, 0, 90)
        $path.AddArc([float]$x, [float]($y + $bh - $d), [float]$d, [float]$d, 90, 90)
        $path.CloseFigure()
        $g.FillPath($bFill, $path)
        $g.DrawPath($pBdr, $path)
        $path.Dispose()

        # Tiêu đề khối (phía trên)
        $g.DrawString($name, $fontBlockTitle, $brushTitle, [float]($x + $bw/2), [float]($y + 22), $fmtC)
        if ($subName -ne "") {
            $g.DrawString($subName, $fontBlockSub, $brushPort, [float]($x + $bw/2), [float]($y + 40), $fmtC)
        }

        # Vẽ các cổng Inports (bên trái)
        if ($inports -ne $null -and $inports.Count -gt 0) {
            $inSpacing = ($bh - 60) / ($inports.Count + 1)
            for ($i = 0; $i -lt $inports.Count; $i++) {
                $py = $y + 55 + ($i + 1) * $inSpacing
                # Cổng tam giác nhỏ kiểu Simulink
                $pts = @(
                    [System.Drawing.PointF]::new([float]$x, [float]($py - 5)),
                    [System.Drawing.PointF]::new([float]($x + 8), [float]$py),
                    [System.Drawing.PointF]::new([float]$x, [float]($py + 5))
                )
                $g.FillPolygon($brushPort, $pts)
                $portLbl = "> " + ($i + 1) + "  " + $inports[$i]
                $g.DrawString($portLbl, $fontPort, $brushPort, [float]($x + 12), [float]$py, $fmtL)
            }
        }

        # Vẽ các cổng Outports (bên phải)
        if ($outports -ne $null -and $outports.Count -gt 0) {
            $outSpacing = ($bh - 60) / ($outports.Count + 1)
            for ($i = 0; $i -lt $outports.Count; $i++) {
                $py = $y + 55 + ($i + 1) * $outSpacing
                # Cổng tam giác nhỏ
                $pts = @(
                    [System.Drawing.PointF]::new([float]($x + $bw - 8), [float]($py - 5)),
                    [System.Drawing.PointF]::new([float]($x + $bw), [float]$py),
                    [System.Drawing.PointF]::new([float]($x + $bw - 8), [float]($py + 5))
                )
                $g.FillPolygon($brushPort, $pts)
                $portLbl = $outports[$i] + "  " + ($i + 1) + " >"
                $g.DrawString($portLbl, $fontPort, $brushPort, [float]($x + $bw - 12), [float]$py, $fmtR)
            }
        }
    }

    # Hàm lấy tọa độ Y của cổng
    function Get-InportY($y, $bh, $count, $idx) {
        $sp = ($bh - 60) / ($count + 1)
        return $y + 55 + ($idx + 1) * $sp
    }
    function Get-OutportY($y, $bh, $count, $idx) {
        $sp = ($bh - 60) / ($count + 1)
        return $y + 55 + ($idx + 1) * $sp
    }

    # Hàm vẽ đường dây tín hiệu Simulink
    function Draw-SigLine($pts, $labelMain, $labelSub, $labelAtSegIdx = 0, [bool]$isFeed = $false) {
        $pColor = if ($isFeed) { $cLineFeed } else { $cLine }
        $pWidth = if ($isFeed) { 2.4 } else { 1.6 }
        $p = [System.Drawing.Pen]::new($pColor, [float]$pWidth)
        for ($i = 0; $i -lt ($pts.Count - 2); $i += 2) {
            $g.DrawLine($p, [float]$pts[$i], [float]$pts[$i+1], [float]$pts[$i+2], [float]$pts[$i+3])
        }
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(4, 4)
        $p.CustomEndCap = $cap
        $last = $pts.Count - 4
        $g.DrawLine($p, [float]$pts[$last], [float]$pts[$last+1], [float]$pts[$last+2], [float]$pts[$last+3])
        $p.Dispose()
        $cap.Dispose()

        if ($labelMain -ne "") {
            $lx = ($pts[$labelAtSegIdx*2] + $pts[$labelAtSegIdx*2 + 2]) / 2
            $ly = ($pts[$labelAtSegIdx*2 + 1] + $pts[$labelAtSegIdx*2 + 3]) / 2
            $sz = $g.MeasureString($labelMain, $fontSignal)
            $g.FillRectangle($brushLabelBg, [float]($lx - $sz.Width/2 - 4), [float]($ly - 13), [float]($sz.Width + 8), [float]26)
            $brushS = if ($isFeed) { [System.Drawing.SolidBrush]::new($cLineFeed) } else { $brushTitle }
            $g.DrawString($labelMain, $fontSignal, $brushS, [float]$lx, [float]($ly - 3), $fmtC)
            if ($labelSub -ne "") {
                $g.DrawString($labelSub, $fontSignalSub, $brushPort, [float]$lx, [float]($ly + 10), $fmtC)
            }
            if ($isFeed) { $brushS.Dispose() }
        }
    }

    # ==================== BỐ TRÍ CÁC KHỐI CHÍNH (THEO BUILD_REMUS100_ESEKF_MODEL.M) ====================
    # KHỐI 1: ALOS3D Guidance & Control (Bên trái)
    $bCtrl_x = 50; $bCtrl_y = 170; $bCtrl_w = 260; $bCtrl_h = 390
    $inCtrl  = @("pos_est (3x1)", "vel_est (3x1)", "euler_est (3x1)", "gyro_meas (3x1)")
    $outCtrl = @("ui (3x1)", "guidance_info (4x1)")
    Draw-SimBlock $bCtrl_x $bCtrl_y $bCtrl_w $bCtrl_h "ALOS3D Guidance & Control" "(sfun_alos3d_control.m)" $inCtrl $outCtrl $brushCtrl $penCtrl

    # KHỐI 2: REMUS 100 Plant (6-DOF) (Giữa trái)
    $bPlant_x = 450; $bPlant_y = 170; $bPlant_w = 270; $bPlant_h = 390
    $inPlant  = @("ui (3x1)", "Vc (1x1)", "betaVc (1x1)")
    $outPlant = @("x_phys (12x1)", "xdot (12x1)", "U (1x1)")
    Draw-SimBlock $bPlant_x $bPlant_y $bPlant_w $bPlant_h "REMUS 100 Plant (6-DOF)" "(sfun_remus100_plant.m / Fossen)" $inPlant $outPlant $brushPlant $penPlant

    # NGUỒN DÒNG CHẢY (Constants)
    $curW = 100; $curH = 34
    $curX = 320
    $yVc   = Get-InportY $bPlant_y $bPlant_h $inPlant.Count 1
    $yBeta = Get-InportY $bPlant_y $bPlant_h $inPlant.Count 2

    $g.FillRectangle($brushBlock, [float]$curX, [float]($yVc - $curH/2), [float]$curW, [float]$curH)
    $g.DrawRectangle($penBlock, [float]$curX, [float]($yVc - $curH/2), [float]$curW, [float]$curH)
    $g.DrawString("Vc = 0.5m/s", $fontPort, $brushTitle, [float]($curX + $curW/2), [float]$yVc, $fmtC)

    $g.FillRectangle($brushBlock, [float]$curX, [float]($yBeta - $curH/2), [float]$curW, [float]$curH)
    $g.DrawRectangle($penBlock, [float]$curX, [float]($yBeta - $curH/2), [float]$curW, [float]$curH)
    $g.DrawString("betaVc = 150°", $fontPort, $brushTitle, [float]($curX + $curW/2), [float]$yBeta, $fmtC)

    Draw-SigLine @(($curX + $curW), $yVc, $bPlant_x, $yVc) "" ""
    Draw-SigLine @(($curX + $curW), $yBeta, $bPlant_x, $yBeta) "" ""

    # KHỐI 3: Sensor Suite (Giữa phải)
    $bSens_x = 840; $bSens_y = 130; $bSens_w = 260; $bSens_h = 470
    $inSens  = @("x_phys (12x1)", "ui (3x1)", "xdot (12x1)")
    $outSens = @("imu_meas (6x1)", "dvl_meas (3x1)", "depth_meas (1x1)", "gnss_meas (7x1)", "mag_meas (3x1)", "flags (4x1)")
    Draw-SimBlock $bSens_x $bSens_y $bSens_w $bSens_h "Sensor Suite (Bơm sai số)" "(sfun_remus100_sensors.m)" $inSens $outSens $brushBlock $penBlock

    # KHỐI 4: ES-EKF 19 Navigation (Bên phải - TRỌNG TÂM)
    $bEskf_x = 1220; $bEskf_y = 110; $bEskf_w = 290; $bEskf_h = 510
    $inEskf  = @("imu_meas", "dvl_meas", "depth_meas", "gnss_meas", "mag_meas", "flags")
    $outEskf = @("pos_est (3x1)", "vel_est (3x1)", "euler_est (3x1)", "boresight_est (3x1)", "scale_est (1x1)", "cov_diag (19x1)", "status (4x1)")
    Draw-SimBlock $bEskf_x $bEskf_y $bEskf_w $bEskf_h "ES-EKF 19 Navigation" "(sfun_esekf19.m / C2000 DSP)" $inEskf $outEskf $brushEskf $penEskf

    # ==================== ĐẤU NỐI ĐƯỜNG DÂY TÍN HIỆU TIẾN ====================
    # 1. Từ ALOS3D Control xuất ui (port 1) -> Plant (port 1) & Sensor Suite (port 2)
    $yCtrl_ui = Get-OutportY $bCtrl_y $bCtrl_h $outCtrl.Count 0
    $yPlant_ui = Get-InportY $bPlant_y $bPlant_h $inPlant.Count 0
    $ySens_ui  = Get-InportY $bSens_y $bSens_h $inSens.Count 1

    # Dây ui -> Plant
    Draw-SigLine @(
        ($bCtrl_x + $bCtrl_w), $yCtrl_ui,
        $bPlant_x, $yPlant_ui
    ) "ui = [delta_r, delta_s, n_p]^T" "(Lực lái & RPM chân vịt)" 0

    # Nhánh rẽ ui -> Sensor Suite (để sinh nhiễu động cơ cho từ kế)
    Draw-SigLine @(
        ($bCtrl_x + $bCtrl_w + 50), $yCtrl_ui,
        ($bCtrl_x + $bCtrl_w + 50), 90,
        780, 90,
        780, $ySens_ui,
        $bSens_x, $ySens_ui
    ) "" "" 1

    # 2. Từ Plant xuất x_phys (port 1) & xdot (port 2) -> Sensor Suite
    $yPlant_xphys = Get-OutportY $bPlant_y $bPlant_h $outPlant.Count 0
    $yPlant_xdot  = Get-OutportY $bPlant_y $bPlant_h $outPlant.Count 1
    $ySens_xphys  = Get-InportY $bSens_y $bSens_h $inSens.Count 0
    $ySens_xdot   = Get-InportY $bSens_y $bSens_h $inSens.Count 2

    Draw-SigLine @(
        ($bPlant_x + $bPlant_w), $yPlant_xphys,
        $bSens_x, $ySens_xphys
    ) "x_phys (12-DOF)" "(Trạng thái thật)" 0

    Draw-SigLine @(
        ($bPlant_x + $bPlant_w), $yPlant_xdot,
        $bSens_x, $ySens_xdot
    ) "xdot (12-DOF)" "(Gia tốc riêng thật)" 0

    # 3. Từ Sensor Suite (6 cổng) -> ES-EKF Navigation (6 cổng)
    $sigNames = @("IMU (100 Hz)", "DVL (5 Hz)", "Depth (5 Hz)", "GNSS (5 Hz)", "Từ kế (5 Hz)", "Flags")
    for ($k = 0; $k -lt 6; $k++) {
        $yS = Get-OutportY $bSens_y $bSens_h $outSens.Count $k
        $yE = Get-InportY $bEskf_y $bEskf_h $inEskf.Count $k
        Draw-SigLine @(
            ($bSens_x + $bSens_w), $yS,
            ($bSens_x + $bSens_w + 35), $yS,
            ($bSens_x + $bSens_w + 35), $yE,
            $bEskf_x, $yE
        ) $sigNames[$k] "" 1
    }

    # ==================== ĐẤU NỐI ĐƯỜNG DÂY PHẢN HỒI (FEEDBACK KHÉP VÒNG) ====================
    # Từ ES-EKF port 1 (pos_est), port 2 (vel_est), port 3 (euler_est)
    # Gom qua bus phản hồi phía dưới để chạy ngược về ALOS3D Guidance & Control!
    $yE_pos = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 0
    $yE_vel = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 1
    $yE_eul = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 2

    $yC_pos = Get-InportY $bCtrl_y $bCtrl_h $inCtrl.Count 0
    $yC_vel = Get-InportY $bCtrl_y $bCtrl_h $inCtrl.Count 1
    $yC_eul = Get-InportY $bCtrl_y $bCtrl_h $inCtrl.Count 2

    # Đường phản hồi chính (Bus Feedback màu xanh ngọc nổi bật)
    $feedBusY = 700
    Draw-SigLine @(
        ($bEskf_x + $bEskf_w), $yE_pos,
        1550, $yE_pos,
        1550, $feedBusY,
        25, $feedBusY,
        25, $yC_pos,
        $bCtrl_x, $yC_pos
    ) "ĐƯỜNG PHẢN HỒI DẪN ĐƯỜNG KHÉP VÒNG (CLOSED-LOOP FEEDBACK - 100 Hz)" "pos_est, vel_est, euler_est xuất cho ALOS3D Autopilot" 2 $true

    Draw-SigLine @(
        ($bEskf_x + $bEskf_w), $yE_vel,
        1535, $yE_vel,
        1535, ($feedBusY + 20),
        35, ($feedBusY + 20),
        35, $yC_vel,
        $bCtrl_x, $yC_vel
    ) "" "" 2 $true

    Draw-SigLine @(
        ($bEskf_x + $bEskf_w), $yE_eul,
        1520, $yE_eul,
        1520, ($feedBusY + 40),
        42, ($feedBusY + 40),
        42, $yC_eul,
        $bCtrl_x, $yC_eul
    ) "" "" 2 $true

    # ==================== CÁC KHỐI TO WORKSPACE (XUẤT NGHIỆM ƯỚC LƯỢNG) ====================
    # ES-EKF port 4 (boresight_est) & port 5 (scale_est) -> To Workspace
    $yE_bs  = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 3
    $yE_sc  = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 4
    $yE_cov = Get-OutportY $bEskf_y $bEskf_h $outEskf.Count 5

    function Draw-ToWorkspace($x, $y, $name) {
        $sw = 120; $sh = 26
        $g.FillRectangle($brushSink, [float]$x, [float]($y - $sh/2), [float]$sw, [float]$sh)
        $g.DrawRectangle($penBlock, [float]$x, [float]($y - $sh/2), [float]$sw, [float]$sh)
        $g.DrawString($name, $fontSink, $brushTitle, [float]($x + $sw/2), [float]$y, $fmtC)
        Draw-SigLine @($x, $y, ($x - 30), $y) "" ""
    }

    $wsX = 1420
    # Port 4: Boresight
    Draw-SigLine @(($bEskf_x + $bEskf_w), $yE_bs, ($wsX + 160), $yE_bs) "boresight_sim [Roll, Pitch, Yaw]" "(Ước lượng góc lệch Boresight DVL)" 0
    # Port 5: Scale Factor
    Draw-SigLine @(($bEskf_x + $bEskf_w), $yE_sc, ($wsX + 160), $yE_sc) "scale_sim" "(Hệ số tỷ lệ DVL)" 0

    # KHUNG CHÚ THÍCH KỸ THUẬT DƯỚI ĐÁY
    $boxNoteY = 790; $boxNoteH = 140
    $g.FillRectangle($brushBlock, [float]50, [float]$boxNoteY, [float]($w - 100), [float]$boxNoteH)
    $g.DrawRectangle($penBlock, [float]50, [float]$boxNoteY, [float]($w - 100), [float]$boxNoteH)

    $g.DrawString("NGUYÊN LÝ VẬN HÀNH VÒNG KÍN TRONG MÔ PHỎNG:", $fontBlockTitle, $brushTitle, [float]70, [float]($boxNoteY + 22), $fmtL)
    $notes = @(
        "1. Tàu REMUS 100 (Fossen 6-DOF) nhận lệnh điều khiển ui = [delta_r, delta_s, n_p]^T và dòng chảy Vc để sinh ra chuyển động thực (x_phys, xdot).",
        "2. Bộ Sensor Suite lấy trạng thái thật, bơm sai số cơ khí vật lý: Boresight lệch 3 trục (+1.5°, -2.0°, +3.0°), Scale Factor (+1.5%), IMU bias và từ dư vỏ tàu.",
        "3. Bộ định vị ES-EKF nhận 6 cổng đo, tự động ước lượng sai số dẫn đường và tự bóc tách trực tuyến Boresight và Scale Factor của DVL.",
        "4. Dữ liệu ước lượng sạch (pos_est, vel_est, euler_est) được đưa vào ALOS3D Autopilot để tính lệnh bẻ lái mới -> Khép kín 100% vòng lặp điều khiển thời gian thực."
    )
    for ($m = 0; $m -lt $notes.Count; $m++) {
        $g.DrawString($notes[$m], $fontBody, $brushBody, [float]70, [float]($boxNoteY + 48 + $m * 22), $fmtL)
    }

    # Lưu định dạng PNG & JPG
    $bmp.Save($pngPath, [System.Drawing.Imaging.ImageFormat]::Png)
    $codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq "image/jpeg" }
    $encoderParams = [System.Drawing.Imaging.EncoderParameters]::new(1)
    $encoderParams.Param[0] = [System.Drawing.Imaging.EncoderParameter]::new([System.Drawing.Imaging.Encoder]::Quality, [long]98)
    $bmp.Save($jpgPath, $codec, $encoderParams)

    $g.Dispose()
    $bmp.Dispose()
    $brushBg.Dispose()
    $brushBlock.Dispose()
    $brushEskf.Dispose()
    $brushPlant.Dispose()
    $brushCtrl.Dispose()
    $brushSink.Dispose()
    $brushTitle.Dispose()
    $brushBody.Dispose()
    $brushPort.Dispose()
    $brushLabelBg.Dispose()
    $penGrid.Dispose()
    $penBlock.Dispose()
    $penEskf.Dispose()
    $penPlant.Dispose()
    $penCtrl.Dispose()
}

$darkPng  = Join-Path $PSScriptRoot "figure_simulink_remus100_esekf_dark.png"
$darkJpg  = Join-Path $PSScriptRoot "figure_simulink_remus100_esekf_dark.jpg"
$lightPng = Join-Path $PSScriptRoot "figure_simulink_remus100_esekf_light.png"
$lightJpg = Join-Path $PSScriptRoot "figure_simulink_remus100_esekf_light.jpg"

Build-SimulinkFigure $true  $darkJpg  $darkPng
Build-SimulinkFigure $false $lightJpg $lightPng

Write-Output "[THANH CONG 100%] Da tao xong Figure Mo hinh Simulink remus100_esekf_integrated:"
Write-Output "1. Dark JPG : $darkJpg"
Write-Output "2. Dark PNG : $darkPng"
Write-Output "3. Light JPG: $lightJpg"
Write-Output "4. Light PNG: $lightPng"

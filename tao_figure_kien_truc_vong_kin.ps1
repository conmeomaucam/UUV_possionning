# tao_figure_kien_truc_vong_kin.ps1
# Tạo Figure Sơ đồ khối kiến trúc vòng kín: Tàu Remus 100 Fossen <-> Cảm biến <-> TI C2000 ES-EKF <-> ALOS3D Autopilot
# Hoàn toàn bằng ngôn ngữ kỹ thuật trực quan, KHÔNG công thức toán, sẵn sàng chèn vào báo cáo Word / slide thuyết minh sếp.

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Drawing

function Build-ArchDiagram([bool]$isDark, [string]$jpgPath, [string]$pngPath) {
    # Khổ ngang (Landscape 16:9 hoặc tỷ lệ vàng) rất đẹp cho Word / PowerPoint
    $w = 1600
    $h = 960

    $bmp = [System.Drawing.Bitmap]::new($w, $h)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

    if ($isDark) {
        $cBg         = [System.Drawing.Color]::FromArgb(24, 25, 28)       # Nền tối (#18191c)
        $cBoxFill    = [System.Drawing.Color]::FromArgb(38, 40, 46)       # Hộp tối (#26282e)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(80, 85, 98)       # Viền hộp
        $cBoxHighlight = [System.Drawing.Color]::FromArgb(48, 52, 62)     # Hộp TI C2000 nổi bật
        $cBorderHl   = [System.Drawing.Color]::FromArgb(0, 180, 216)      # Viền xanh ngọc công nghệ
        $cText       = [System.Drawing.Color]::FromArgb(242, 245, 250)   # Chữ trắng rõ
        $cTextTitle  = [System.Drawing.Color]::FromArgb(255, 255, 255)   # Tiêu đề trắng sáng
        $cTextDesc   = [System.Drawing.Color]::FromArgb(185, 190, 205)   # Nội dung xám nhạt
        $cTextSub    = [System.Drawing.Color]::FromArgb(140, 145, 160)   # Chú thích nhỏ
        $cLine       = [System.Drawing.Color]::FromArgb(120, 125, 140)   # Đường nối xám sáng
        $cLineFeed   = [System.Drawing.Color]::FromArgb(0, 180, 216)      # Đường phản hồi điều khiển
        $cLabelBg    = [System.Drawing.Color]::FromArgb(24, 25, 28)
        $cTagHwFill  = [System.Drawing.Color]::FromArgb(200, 35, 50)       # Tag Hardware thật màu đỏ
    } else {
        $cBg         = [System.Drawing.Color]::White
        $cBoxFill    = [System.Drawing.Color]::FromArgb(246, 248, 252)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(170, 180, 195)
        $cBoxHighlight = [System.Drawing.Color]::FromArgb(240, 247, 255)
        $cBorderHl   = [System.Drawing.Color]::FromArgb(0, 120, 200)
        $cText       = [System.Drawing.Color]::FromArgb(20, 25, 35)
        $cTextTitle  = [System.Drawing.Color]::FromArgb(10, 15, 25)
        $cTextDesc   = [System.Drawing.Color]::FromArgb(50, 60, 75)
        $cTextSub    = [System.Drawing.Color]::FromArgb(100, 110, 125)
        $cLine       = [System.Drawing.Color]::FromArgb(70, 80, 95)
        $cLineFeed   = [System.Drawing.Color]::FromArgb(0, 120, 200)
        $cLabelBg    = [System.Drawing.Color]::White
        $cTagHwFill  = [System.Drawing.Color]::FromArgb(220, 40, 50)
    }

    $brushBg      = [System.Drawing.SolidBrush]::new($cBg)
    $brushBox     = [System.Drawing.SolidBrush]::new($cBoxFill)
    $brushBoxHl   = [System.Drawing.SolidBrush]::new($cBoxHighlight)
    $brushText    = [System.Drawing.SolidBrush]::new($cText)
    $brushTitle   = [System.Drawing.SolidBrush]::new($cTextTitle)
    $brushDesc    = [System.Drawing.SolidBrush]::new($cTextDesc)
    $brushSub     = [System.Drawing.SolidBrush]::new($cTextSub)
    $brushLabelBg = [System.Drawing.SolidBrush]::new($cLabelBg)
    $brushTagHw   = [System.Drawing.SolidBrush]::new($cTagHwFill)
    $brushWhite   = [System.Drawing.SolidBrush]::new([System.Drawing.Color]::White)

    $penBox       = [System.Drawing.Pen]::new($cBoxBorder, 1.8)
    $penBoxHl     = [System.Drawing.Pen]::new($cBorderHl, 2.5)

    $g.FillRectangle($brushBg, 0, 0, $w, $h)

    # Fonts
    $fontMainTitle = [System.Drawing.Font]::new("Segoe UI", 16.0, [System.Drawing.FontStyle]::Bold)
    $fontBoxHeader = [System.Drawing.Font]::new("Segoe UI", 12.0, [System.Drawing.FontStyle]::Bold)
    $fontBoxSubHdr = [System.Drawing.Font]::new("Segoe UI", 9.5,  [System.Drawing.FontStyle]::Bold)
    $fontBody      = [System.Drawing.Font]::new("Segoe UI", 10.0, [System.Drawing.FontStyle]::Regular)
    $fontBodyBold  = [System.Drawing.Font]::new("Segoe UI", 10.0, [System.Drawing.FontStyle]::Bold)
    $fontLabel     = [System.Drawing.Font]::new("Segoe UI", 9.2,  [System.Drawing.FontStyle]::Regular)
    $fontLabelBold = [System.Drawing.Font]::new("Segoe UI", 9.5,  [System.Drawing.FontStyle]::Bold)
    $fontTag       = [System.Drawing.Font]::new("Segoe UI", 8.5,  [System.Drawing.FontStyle]::Bold)

    $fmtC = [System.Drawing.StringFormat]::new()
    $fmtC.Alignment = [System.Drawing.StringAlignment]::Center
    $fmtC.LineAlignment = [System.Drawing.StringAlignment]::Center

    $fmtL = [System.Drawing.StringFormat]::new()
    $fmtL.Alignment = [System.Drawing.StringAlignment]::Near
    $fmtL.LineAlignment = [System.Drawing.StringAlignment]::Center

    # TIÊU ĐỀ CHÍNH TRÊN CÙNG
    $titleStr = "KIẾN TRÚC MÔ PHỎNG VÒNG KÍN THỜI GIAN THỰC (CLOSED-LOOP HIL 100 Hz)"
    $g.DrawString($titleStr, $fontMainTitle, $brushTitle, [float]($w/2), [float]40, $fmtC)
    $subTitleStr = "Tích hợp Mô hình Fossen 6-DOF, Dòng chảy MSS, Bộ giả lập Đa cảm biến, DSP TI C2000 ES-EKF và ALOS3D Autopilot"
    $g.DrawString($subTitleStr, $fontBody, $brushSub, [float]($w/2), [float]72, $fmtC)

    # Hàm vẽ hộp thông tin có tiêu đề và gạch đầu dòng
    function Draw-Card($x, $y, $bw, $bh, $title, $subTitle, $lines, [bool]$isHl = $false, [string]$badge = "") {
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = 8; $d = $rad * 2
        $path.AddArc([float]$x, [float]$y, [float]$d, [float]$d, 180, 90)
        $path.AddArc([float]($x + $bw - $d), [float]$y, [float]$d, [float]$d, 270, 90)
        $path.AddArc([float]($x + $bw - $d), [float]($y + $bh - $d), [float]$d, [float]$d, 0, 90)
        $path.AddArc([float]$x, [float]($y + $bh - $d), [float]$d, [float]$d, 90, 90)
        $path.CloseFigure()

        $bFill = if ($isHl) { $brushBoxHl } else { $brushBox }
        $pBorder = if ($isHl) { $penBoxHl } else { $penBox }
        $g.FillPath($bFill, $path)
        $g.DrawPath($pBorder, $path)
        $path.Dispose()

        # Tiêu đề Card
        $hdrY = $y + 22
        $g.DrawString($title, $fontBoxHeader, $brushTitle, [float]($x + 18), [float]$hdrY, $fmtL)
        if ($subTitle -ne "") {
            $g.DrawString($subTitle, $fontBoxSubHdr, $brushSub, [float]($x + 18), [float]($hdrY + 22), $fmtL)
        }

        # Huy hiệu nếu có (vd: HARDWARE THẬT)
        if ($badge -ne "") {
            $badgeW = 120; $badgeH = 22
            $badgeX = $x + $bw - $badgeW - 14; $badgeY = $y + 12
            $g.FillRectangle($brushTagHw, [float]$badgeX, [float]$badgeY, [float]$badgeW, [float]$badgeH)
            $g.DrawString($badge, $fontTag, $brushWhite, [float]($badgeX + $badgeW/2), [float]($badgeY + $badgeH/2), $fmtC)
        }

        # Đường kẻ ngang phân cách
        $pDiv = [System.Drawing.Pen]::new($cBoxBorder, 1.0)
        $divY = $y + 52
        $g.DrawLine($pDiv, [float]($x + 15), [float]$divY, [float]($x + $bw - 15), [float]$divY)
        $pDiv.Dispose()

        # Nội dung từng dòng
        $bodyStartY = $divY + 16
        $lineH = 22
        for ($i = 0; $i -lt $lines.Count; $i++) {
            $curY = $bodyStartY + ($i * $lineH)
            $g.DrawString($lines[$i], $fontBody, $brushDesc, [float]($x + 18), [float]$curY, $fmtL)
        }
    }

    # Hàm vẽ mũi tên có nhãn trên đường
    function Draw-ArrowLabeled($pStart, $pEnd, $labelMain, $labelSub, [bool]$isFeed = $false) {
        $lineColor = if ($isFeed) { $cLineFeed } else { $cLine }
        $p = [System.Drawing.Pen]::new($lineColor, 2.2)
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $g.DrawLine($p, [float]$pStart.X, [float]$pStart.Y, [float]$pEnd.X, [float]$pEnd.Y)
        $p.Dispose()
        $cap.Dispose()

        if ($labelMain -ne "") {
            $midX = ($pStart.X + $pEnd.X) / 2
            $midY = ($pStart.Y + $pEnd.Y) / 2
            $sz = $g.MeasureString($labelMain, $fontLabelBold)
            $g.FillRectangle($brushLabelBg, [float]($midX - $sz.Width/2 - 4), [float]($midY - 14), [float]($sz.Width + 8), [float]28)
            $brushL = if ($isFeed) { [System.Drawing.SolidBrush]::new($cLineFeed) } else { $brushTitle }
            $g.DrawString($labelMain, $fontLabelBold, $brushL, [float]$midX, [float]($midY - 4), $fmtC)
            if ($labelSub -ne "") {
                $g.DrawString($labelSub, $fontLabel, $brushSub, [float]$midX, [float]($midY + 10), $fmtC)
            }
            if ($isFeed) { $brushL.Dispose() }
        }
    }

    # Hàm vẽ đường gấp khúc có nhãn
    function Draw-PolyArrowLabeled($pts, $labelMain, $labelSub, $labelAtPtIdx = 1, [bool]$isFeed = $false) {
        $lineColor = if ($isFeed) { $cLineFeed } else { $cLine }
        $p = [System.Drawing.Pen]::new($lineColor, 2.2)
        for ($i = 0; $i -lt ($pts.Count - 2); $i += 2) {
            $g.DrawLine($p, [float]$pts[$i], [float]$pts[$i+1], [float]$pts[$i+2], [float]$pts[$i+3])
        }
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $last = $pts.Count - 4
        $g.DrawLine($p, [float]$pts[$last], [float]$pts[$last+1], [float]$pts[$last+2], [float]$pts[$last+3])
        $p.Dispose()
        $cap.Dispose()

        if ($labelMain -ne "") {
            $lx = ($pts[$labelAtPtIdx*2] + $pts[$labelAtPtIdx*2 + 2]) / 2
            $ly = ($pts[$labelAtPtIdx*2 + 1] + $pts[$labelAtPtIdx*2 + 3]) / 2
            $sz = $g.MeasureString($labelMain, $fontLabelBold)
            $g.FillRectangle($brushLabelBg, [float]($lx - $sz.Width/2 - 6), [float]($ly - 14), [float]($sz.Width + 12), [float]28)
            $brushL = if ($isFeed) { [System.Drawing.SolidBrush]::new($cLineFeed) } else { $brushTitle }
            $g.DrawString($labelMain, $fontLabelBold, $brushL, [float]$lx, [float]($ly - 4), $fmtC)
            if ($labelSub -ne "") {
                $g.DrawString($labelSub, $fontLabel, $brushSub, [float]$lx, [float]($ly + 10), $fmtC)
            }
            if ($isFeed) { $brushL.Dispose() }
        }
    }

    # ==================== BỐ TRÍ CÁC KHỐI CHÍNH ====================
    # TẦNG TRÊN (Chuyển tiếp Dữ liệu: Tàu -> Cảm biến -> DSP C2000)
    $cardW = 440
    $cardH = 265
    $yTop  = 130

    # KHỐI 1: MÔ HÌNH TÀU REMUS 100 FOSSEN 6-DOF
    $k1_x = 70; $k1_y = $yTop
    Draw-Card $k1_x $k1_y $cardW $cardH "1. MÔ HÌNH TÀU REMUS 100" "(Động lực học phi tuyến Fossen 6-DOF & RK4)" @(
        "• Đầu vào nhận: Lực đẩy chân vịt, bánh lái đuôi, cánh lặn",
        "• Thủy động lực học: Khối lượng tàu + Khối lượng nước kèm",
        "• Lực nâng thân, lực cản dòng cắt ngang, cản ma sát",
        "• Ổn định tự nhiên: Trọng tâm CG thấp hơn Tâm nổi CB 2cm",
        "• Tích phân số học Runge-Kutta bậc 4 (RK4) ở tần số 100 Hz",
        "→ Đầu ra: Vị trí, Vận tốc, Góc hướng, Gia tốc thực"
    )

    # KHỐI 2: BỘ GIẢ LẬP ĐA CẢM BIẾN (SENSOR EMULATOR)
    $k2_x = 580; $k2_y = $yTop
    Draw-Card $k2_x $k2_y $cardW $cardH "2. BỘ GIẢ LẬP ĐA CẢM BIẾN" "(Mô hình hóa vật lý theo Datasheet nhà sản xuất)" @(
        "• IMU VN-210-S (100 Hz): Lực riêng, vận tốc góc, bias trôi",
        "• DVL A125 (5 Hz): Vận tốc đáy, cánh tay đòn 0.5m",
        "  ★ Bơm góc lệch Boresight DVL: Roll +1.5°, Pitch -2.0°, Yaw +3.0°",
        "  ★ Bơm sai số hệ số tỷ lệ Scale Factor: +1.50%",
        "• Áp kế Bar30 (5 Hz): Đo độ sâu lặn qua áp suất nước",
        "• Từ kế (5 Hz): Nhiễu từ dư vỏ tàu Hard/Soft-Iron & Motor",
        "• GNSS RTK (5 Hz): Tự động cắt khi lặn z > 0.5m"
    )

    # KHỐI 3: DSP TI C2000 ES-EKF 19 TRẠNG THÁI (TRỌNG TÂM CÔNG NGHỆ)
    $k3_x = 1090; $k3_y = $yTop
    Draw-Card $k3_x $k3_y $cardW $cardH "3. BỘ ĐỊNH VỊ ES-EKF 19" "(DSP TI TMS320F28379D Dual-Core)" @(
        "• CPU1 (200 MHz): Giao tiếp UART 921,600 bps & Check CRC16",
        "• CPU2 (200 MHz + FPU): Chạy thuật toán ES-EKF 19 trạng thái",
        "• Dự báo quán tính (100 Hz): Tích phân INS Mechanization",
        "• Cập nhật đo lường (5 Hz): Cổng loại trừ rác NIS Chi-Square",
        "  ★ TỰ BÓC TÁCH VÀ ƯỚC LƯỢNG TRỰC TUYẾN:",
        "    Góc lệch Boresight 3 trục & Hệ số tỷ lệ DVL",
        "→ Xuất dữ liệu: Vị trí, Vận tốc, Góc hướng đã bù sạch sai số"
    ) $true "HARDWARE THẬT 100%"

    # ==================== TẦNG DƯỚI (Môi trường & Bộ điều khiển khép vòng) ====================
    $yBot = 580

    # KHỐI 4: MÔI TRƯỜNG DÒNG CHẢY ĐẠI DƯƠNG (MSS TOOLBOX)
    $k4_x = 70; $k4_y = $yBot
    Draw-Card $k4_x $k4_y $cardW 250 "4. MÔI TRƯỜNG BIỂN & DÒNG CHẢY" "(Marine Systems Simulator - MSS)" @(
        "• Dòng chảy đại dương 3D: Vận tốc dòng Vc = 0.5 m/s",
        "• Hướng dòng chảy tới: 150° (tạt chéo ngược hướng tàu)",
        "• Tính toán Vận tốc tương đối với khối nước:",
        "  Tàu chịu lực cản theo vận tốc tương đối nu_r = nu - nu_c",
        "• Mô hình trọng trường Fossen theo vĩ độ đảo Bạch Long Vĩ",
        "• Địa từ trường Trái Đất theo mô hình WMM"
    )

    # KHỐI 5: BỘ DẪN ĐƯỜNG VÀ ĐIỀU KHIỂN TỰ HÀNH (AUTOPILOT)
    $k5_x = 835; $k5_y = $yBot
    $k5_w = 695
    Draw-Card $k5_x $k5_y $k5_w 250 "5. BỘ DẪN ĐƯỜNG & ĐIỀU KHIỂN TỰ HÀNH (AUTOPILOT)" "(Thuật toán thích nghi ALOS3D & Điều khiển mặt trượt ISMC)" @(
        "• Nhận dữ liệu định vị: Lấy Vị trí, Vận tốc, Góc hướng ước lượng chuẩn xác từ DSP TI C2000",
        "• Thuật toán dẫn đường 3D ALOS3D: Tự động tính góc hướng và góc chúi tối ưu để bám sát tim đường Waypoint",
        "• Bộ điều khiển trượt tích phân (ISMC): Triệt tiêu hoàn toàn góc dạt do dòng chảy đại dương tác động",
        "• Tính toán lệnh cơ cấu chấp hành xuất cho tàu: Góc bẻ bánh lái hướng, góc bẻ cánh lặn, tốc độ vòng tua chân vịt",
        "→ Khép kín 100% vòng lặp điều khiển phản hồi theo thời gian thực (Closed-Loop Pacing 100 Hz)"
    )

    # ==================== ĐƯỜNG NỐI VÀ MŨI TÊN LIÊN KẾT ====================
    # Mũi tên 1: Khối 1 (Tàu) -> Khối 2 (Cảm biến)
    $p1_end   = [System.Drawing.PointF]::new(($k1_x + $cardW), ($yTop + $cardH/2))
    $p2_start = [System.Drawing.PointF]::new($k2_x, ($yTop + $cardH/2))
    Draw-ArrowLabeled $p1_end $p2_start "Chuyển động thực" "Vị trí, Vận tốc, Gia tốc, Góc hướng"

    # Mũi tên 2: Khối 2 (Cảm biến) -> Khối 3 (DSP TI C2000)
    $p2_end   = [System.Drawing.PointF]::new(($k2_x + $cardW), ($yTop + $cardH/2))
    $p3_start = [System.Drawing.PointF]::new($k3_x, ($yTop + $cardH/2))
    Draw-ArrowLabeled $p2_end $p3_start "Gói tin thô 104B (TX)" "UART 921,600 bps + CRC16"

    # Mũi tên 3: Khối 4 (Môi trường MSS) -> Khối 1 (Tàu)
    $p4_top = [System.Drawing.PointF]::new(($k4_x + $cardW/2), $yBot)
    $p1_bot = [System.Drawing.PointF]::new(($k1_x + $cardW/2), ($yTop + $cardH))
    Draw-ArrowLabeled $p4_top $p1_bot "Tác động tự nhiên" "Dòng chảy nu_c & Lực nổi B"

    # Mũi tên 4: Khối 3 (DSP TI C2000) -> Khối 5 (Autopilot)
    $p3_bot = [System.Drawing.PointF]::new(($k3_x + $cardW/2), ($yTop + $cardH))
    $p5_top = [System.Drawing.PointF]::new(($k3_x + $cardW/2), $yBot)
    Draw-ArrowLabeled $p3_bot $p5_top "Nghiệm ước lượng 104B (RX)" "Vị trí, Vận tốc, Góc hướng đã lọc"

    # Mũi tên 5 (VÒNG PHẢN HỒI ĐIỀU KHIỂN - KHÉP VÒNG): Khối 5 (Autopilot) -> quay lại Khối 1 (Tàu)
    # Tuyến đường: Từ cạnh trái Khối 5 (x=835, y=705) đi sang trái tới x=420, rồi đi lên cạnh đáy Khối 1 (x=420, y=395)
    $feedY = $yBot + 125
    Draw-PolyArrowLabeled @(
        $k5_x, $feedY,
        ($k1_x + $cardW - 40), $feedY,
        ($k1_x + $cardW - 40), ($yTop + $cardH)
    ) "LỆNH ĐIỀU KHIỂN KHÉP VÒNG" "Góc bánh lái hướng, cánh lặn, RPM chân vịt" 0 $true

    # Lưu định dạng PNG
    $bmp.Save($pngPath, [System.Drawing.Imaging.ImageFormat]::Png)

    # Lưu định dạng JPG chất lượng cao 98%
    $codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq "image/jpeg" }
    $encoderParams = [System.Drawing.Imaging.EncoderParameters]::new(1)
    $encoderParams.Param[0] = [System.Drawing.Imaging.EncoderParameter]::new([System.Drawing.Imaging.Encoder]::Quality, [long]98)
    $bmp.Save($jpgPath, $codec, $encoderParams)

    $g.Dispose()
    $bmp.Dispose()
    $brushBg.Dispose()
    $brushBox.Dispose()
    $brushBoxHl.Dispose()
    $brushText.Dispose()
    $brushTitle.Dispose()
    $brushDesc.Dispose()
    $brushSub.Dispose()
    $brushLabelBg.Dispose()
    $brushTagHw.Dispose()
    $brushWhite.Dispose()
    $penBox.Dispose()
    $penBoxHl.Dispose()
}

$darkPng  = Join-Path $PSScriptRoot "figure_so_do_vong_kin_dark.png"
$darkJpg  = Join-Path $PSScriptRoot "figure_so_do_vong_kin_dark.jpg"
$lightPng = Join-Path $PSScriptRoot "figure_so_do_vong_kin_light.png"
$lightJpg = Join-Path $PSScriptRoot "figure_so_do_vong_kin_light.jpg"

Build-ArchDiagram $true  $darkJpg  $darkPng
Build-ArchDiagram $false $lightJpg $lightPng

Write-Output "[THANH CONG 100%] Da tao xong Figure So do khoi kien truc vong kin:"
Write-Output "1. Dark JPG : $darkJpg"
Write-Output "2. Dark PNG : $darkPng"
Write-Output "3. Light JPG: $lightJpg"
Write-Output "4. Light PNG: $lightPng"

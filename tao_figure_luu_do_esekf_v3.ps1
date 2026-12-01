# tao_figure_luu_do_esekf_v3.ps1
# Tinh chỉnh độ phân giải cao và vị trí đồ họa chuẩn 100% theo Screenshot Mermaid của User

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Drawing

function Build-FlowchartFinal([bool]$isDark, [string]$jpgPath, [string]$pngPath) {
    $w = 1200
    $h = 1960

    $bmp = [System.Drawing.Bitmap]::new($w, $h)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

    if ($isDark) {
        $cBg         = [System.Drawing.Color]::FromArgb(26, 27, 30)       # Nền đen xám cao cấp
        $cBoxFill    = [System.Drawing.Color]::FromArgb(40, 42, 48)       # Khối xám đậm
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(85, 90, 102)      # Viền khối
        $cSubgFill   = [System.Drawing.Color]::FromArgb(20, 21, 24)       # Vùng Subgraph
        $cSubgBorder = [System.Drawing.Color]::FromArgb(62, 65, 74)       # Viền Subgraph
        $cText       = [System.Drawing.Color]::FromArgb(245, 247, 250)   # Chữ trắng rõ
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(165, 170, 185)   # Tiêu đề Subgraph
        $cLine       = [System.Drawing.Color]::FromArgb(140, 145, 160)   # Đường nối xám sáng
        $cPillFill   = [System.Drawing.Color]::FromArgb(40, 42, 48)
        $cPillBorder = [System.Drawing.Color]::FromArgb(95, 100, 115)
        $cLabelBg    = [System.Drawing.Color]::FromArgb(26, 27, 30)
    } else {
        $cBg         = [System.Drawing.Color]::White
        $cBoxFill    = [System.Drawing.Color]::FromArgb(248, 249, 252)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(90, 95, 110)
        $cSubgFill   = [System.Drawing.Color]::FromArgb(253, 253, 255)
        $cSubgBorder = [System.Drawing.Color]::FromArgb(185, 190, 200)
        $cText       = [System.Drawing.Color]::FromArgb(20, 25, 35)
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(75, 80, 92)
        $cLine       = [System.Drawing.Color]::FromArgb(70, 75, 90)
        $cPillFill   = [System.Drawing.Color]::FromArgb(242, 244, 248)
        $cPillBorder = [System.Drawing.Color]::FromArgb(75, 80, 95)
        $cLabelBg    = [System.Drawing.Color]::White
    }

    $brushBg        = [System.Drawing.SolidBrush]::new($cBg)
    $brushBox       = [System.Drawing.SolidBrush]::new($cBoxFill)
    $brushSubg      = [System.Drawing.SolidBrush]::new($cSubgFill)
    $brushText      = [System.Drawing.SolidBrush]::new($cText)
    $brushSubgTitle = [System.Drawing.SolidBrush]::new($cSubgTitle)
    $brushPill      = [System.Drawing.SolidBrush]::new($cPillFill)
    $brushLabelBg   = [System.Drawing.SolidBrush]::new($cLabelBg)

    $penBox         = [System.Drawing.Pen]::new($cBoxBorder, 1.8)
    $penSubg        = [System.Drawing.Pen]::new($cSubgBorder, 1.5)
    $penPill        = [System.Drawing.Pen]::new($cPillBorder, 1.8)

    $g.FillRectangle($brushBg, 0, 0, $w, $h)

    # Fonts
    $fontNodeBold = [System.Drawing.Font]::new("Segoe UI", 12.0, [System.Drawing.FontStyle]::Bold)
    $fontNode     = [System.Drawing.Font]::new("Segoe UI", 11.0, [System.Drawing.FontStyle]::Regular)
    $fontSubg     = [System.Drawing.Font]::new("Segoe UI", 11.5, [System.Drawing.FontStyle]::Bold)
    $fontLabel    = [System.Drawing.Font]::new("Segoe UI", 9.8,  [System.Drawing.FontStyle]::Regular)

    $fmtC = [System.Drawing.StringFormat]::new()
    $fmtC.Alignment = [System.Drawing.StringAlignment]::Center
    $fmtC.LineAlignment = [System.Drawing.StringAlignment]::Center

    # --- HÀM VẼ KHỐI BO TRÒN (Node) ---
    function Draw-BoxCenter($cx, $cy, $bw, $bh, $lines, [bool]$isBoldAll = $false) {
        $x = $cx - ($bw / 2)
        $y = $cy - ($bh / 2)
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = 7; $d = $rad * 2
        $path.AddArc([float]$x, [float]$y, [float]$d, [float]$d, 180, 90)
        $path.AddArc([float]($x + $bw - $d), [float]$y, [float]$d, [float]$d, 270, 90)
        $path.AddArc([float]($x + $bw - $d), [float]($y + $bh - $d), [float]$d, [float]$d, 0, 90)
        $path.AddArc([float]$x, [float]($y + $bh - $d), [float]$d, [float]$d, 90, 90)
        $path.CloseFigure()
        $g.FillPath($brushBox, $path)
        $g.DrawPath($penBox, $path)
        $path.Dispose()

        $n = $lines.Count
        $lineH = 24
        $startY = $y + ($bh - ($n * $lineH)) / 2 + ($lineH / 2)
        for ($i = 0; $i -lt $n; $i++) {
            $f = if ($isBoldAll) { $fontNodeBold } else { $fontNode }
            $g.DrawString($lines[$i], $f, $brushText, [float]$cx, [float]($startY + $i * $lineH), $fmtC)
        }
    }

    # --- HÀM VẼ KHỐI OVAL (Stadium) ---
    function Draw-PillCenter($cx, $cy, $bw, $bh, $text) {
        $x = $cx - ($bw / 2)
        $y = $cy - ($bh / 2)
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = $bh / 2; $d = $rad * 2
        $path.AddArc([float]$x, [float]$y, [float]$d, [float]$d, 90, 180)
        $path.AddArc([float]($x + $bw - $d), [float]$y, [float]$d, [float]$d, 270, 180)
        $path.CloseFigure()
        $g.FillPath($brushPill, $path)
        $g.DrawPath($penPill, $path)
        $path.Dispose()
        $g.DrawString($text, $fontNode, $brushText, [float]$cx, [float]$cy, $fmtC)
    }

    # --- HÀM VẼ HÌNH THOI (Diamond Decision) ---
    function Draw-DiamondCenter($cx, $cy, $dw, $dh, $lines) {
        [System.Drawing.PointF[]]$pts = @(
            [System.Drawing.PointF]::new([float]$cx, [float]($cy - $dh/2)),
            [System.Drawing.PointF]::new([float]($cx + $dw/2), [float]$cy),
            [System.Drawing.PointF]::new([float]$cx, [float]($cy + $dh/2)),
            [System.Drawing.PointF]::new([float]($cx - $dw/2), [float]$cy)
        )
        $g.FillPolygon($brushBox, $pts)
        $g.DrawPolygon($penBox, $pts)

        $n = $lines.Count
        $lineH = 22
        $startY = $cy - ($n * $lineH) / 2 + ($lineH / 2)
        for ($i = 0; $i -lt $n; $i++) {
            $g.DrawString($lines[$i], $fontNode, $brushText, [float]$cx, [float]($startY + $i * $lineH), $fmtC)
        }
    }

    # --- HÀM VẼ MŨI TÊN ---
    function Draw-ArrowStraight($x1, $y1, $x2, $y2) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $g.DrawLine($p, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
        $p.Dispose()
        $cap.Dispose()
    }

    function Draw-PolyArrowPath($points) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        for ($i = 0; $i -lt ($points.Count - 4); $i += 2) {
            $g.DrawLine($p, [float]$points[$i], [float]$points[$i+1], [float]$points[$i+2], [float]$points[$i+3])
        }
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $last = $points.Count - 4
        $g.DrawLine($p, [float]$points[$last], [float]$points[$last+1], [float]$points[$last+2], [float]$points[$last+3])
        $p.Dispose()
        $cap.Dispose()
    }

    function Draw-LineSegment($x1, $y1, $x2, $y2) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        $g.DrawLine($p, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
        $p.Dispose()
    }

    function Draw-TextLabel($text, $cx, $cy) {
        $sz = $g.MeasureString($text, $fontLabel)
        $pad = 4
        $rx = $cx - $sz.Width/2 - $pad
        $ry = $cy - $sz.Height/2 - $pad/2
        $rw = $sz.Width + $pad*2
        $rh = $sz.Height + $pad
        $g.FillRectangle($brushLabelBg, [float]$rx, [float]$ry, [float]$rw, [float]$rh)
        $g.DrawString($text, $fontLabel, $brushSubgTitle, [float]$cx, [float]$cy, $fmtC)
    }

    # ==================== TỌA ĐỘ VÀ BỐ CỤC CHUẨN ====================
    $cx = 710    # Trục chính của dòng xử lý trung tâm

    # SUBGRAPH 1
    $sg1_x = 380; $sg1_y = 195; $sg1_w = 660; $sg1_h = 345
    $g.FillRectangle($brushSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawRectangle($penSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawString("BƯỚC 1: DỰ BÁO QUÁN TÍNH (Tần số cao 100 Hz)", $fontSubg, $brushSubgTitle, [float]($sg1_x + 20), [float]($sg1_y + 14))

    # SUBGRAPH 2 (Mở rộng về phía bên trái để chứa khối Loại bỏ số đo lỗi)
    $sg2_x = 170; $sg2_y = 740; $sg2_w = 870; $sg2_h = 585
    $g.FillRectangle($brushSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawRectangle($penSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawString("BƯỚC 2: CẬP NHẬT ĐO LƯỜNG (Tần số chậm 5 Hz)", $fontSubg, $brushSubgTitle, [float]($sg2_x + 20), [float]($sg2_y + 14))

    # SUBGRAPH 3
    $sg3_x = 380; $sg3_y = 1385; $sg3_w = 660; $sg3_h = 240
    $g.FillRectangle($brushSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawRectangle($penSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawString("BƯỚC 3: BƠM SAI SỐ & TÁI ĐẶT (Inject & Reset)", $fontSubg, $brushSubgTitle, [float]($sg3_x + 20), [float]($sg3_y + 14))

    # 1. Start
    Draw-PillCenter $cx 55 420 45 "Bắt đầu chu kỳ trích mẫu (100 Hz)"
    Draw-ArrowStraight $cx 78 $cx 110

    # 2. Đọc IMU
    Draw-BoxCenter $cx 135 520 50 @("1. Đọc dữ liệu gia tốc & tốc độ góc từ IMU")
    Draw-ArrowStraight $cx 160 $cx 230

    # 3. Bước 1: Khử Bias
    Draw-BoxCenter $cx 255 480 50 @("• Khử sai số trôi (Bias) của cảm biến")
    Draw-ArrowStraight $cx 280 $cx 315

    # 4. Bước 1: Tích phân INS
    Draw-BoxCenter $cx 355 540 80 @(
        "• Tích phân quán tính (INS Mechanization):",
        "Tính Vị trí, Vận tốc, Góc hướng danh định"
    )
    Draw-ArrowStraight $cx 395 $cx 430

    # 5. Bước 1: Lan truyền P
    Draw-BoxCenter $cx 470 520 80 @(
        "• Lan truyền độ bất định",
        "(Ma trận hiệp phương sai P)"
    )
    Draw-ArrowStraight $cx 510 $cx 605

    # 6. Kiểm tra dữ liệu ngoại vi mới (CheckData)
    $dwCheck = 350; $dhCheck = 95
    Draw-DiamondCenter $cx 652 $dwCheck $dhCheck @(
        "Có dữ liệu DVL / Độ sâu mới?",
        "(Chu kỳ 5 Hz)"
    )

    # Nhánh "CÓ" -> BƯỚC 2
    Draw-ArrowStraight $cx 700 $cx 775
    Draw-TextLabel "Có" ($cx + 25) 728

    # 7. Bước 2: So sánh vận tốc
    Draw-BoxCenter $cx 802 540 55 @("• So sánh vận tốc DVL / độ sâu thực tế với dự báo")
    Draw-ArrowStraight $cx 830 $cx 868

    # 8. Bước 2: Kiểm tra chất lượng (Chi-Square)
    $dwGate = 330; $dhGate = 95
    Draw-DiamondCenter $cx 915 $dwGate $dhGate @(
        "Kiểm tra chất lượng đo?",
        "(Phát hiện mất đáy DVL, bọt khí)"
    )

    # Nhánh "ĐẠT CHUẨN" -> Kalman K
    Draw-ArrowStraight $cx 963 $cx 1015
    Draw-TextLabel "Đạt chuẩn" ($cx + 42) 985

    # Nhánh "BỊ LỖI / MẤT ĐÁY" -> Loại bỏ số đo lỗi
    $rej_cx = 295; $rej_cy = 915; $rej_w = 190; $rej_h = 70
    $gateLeft_x = $cx - ($dwGate / 2) # 545
    $rejRight_x = $rej_cx + ($rej_w / 2) # 390
    Draw-ArrowStraight $gateLeft_x 915 $rejRight_x 915
    Draw-TextLabel "Bị lỗi / Mất đáy" 468 895

    # Khối Loại bỏ số đo lỗi
    Draw-BoxCenter $rej_cx $rej_cy $rej_w $rej_h @("Loại bỏ số đo lỗi", "(Chống phân kỳ bộ lọc)")

    # 9. Bước 2: Tính Kalman K
    Draw-BoxCenter $cx 1042 540 55 @("• Tính toán trọng số tối ưu (Hệ số khuếch đại Kalman K)")
    Draw-ArrowStraight $cx 1070 $cx 1105

    # 10. Bước 2: Ước lượng sai số
    Draw-BoxCenter $cx 1145 580 80 @(
        "• Ước lượng sai số dẫn đường,",
        "Góc lệch Boresight 3 trục và Hệ số tỷ lệ DVL"
    )
    Draw-ArrowStraight $cx 1185 $cx 1220

    # 11. Bước 2: Thu hẹp P
    Draw-BoxCenter $cx 1248 500 55 @("• Thu hẹp ma trận độ bất định P")
    Draw-ArrowStraight $cx 1275 $cx 1420

    # 12. Bước 3: Bơm sai số (Inject)
    Draw-BoxCenter $cx 1465 600 85 @(
        "• Hiệu chỉnh bù sai số vào Vị trí, Vận tốc, Góc hướng",
        "• Bù sai số góc lệch Boresight & Hệ số tỷ lệ DVL"
    )
    Draw-ArrowStraight $cx 1508 $cx 1545

    # 13. Bước 3: Tái đặt vector sai số về 0 (Reset)
    Draw-BoxCenter $cx 1572 440 55 @("• Tái đặt vector sai số về 0 (Reset)")

    # ==================== ĐƯỜNG NỐI ĐẾN OutputNav ====================
    $nav_w = 340; $nav_h = 55
    $nav_cy = 1720
    $navTop_y = $nav_cy - ($nav_h / 2) # 1692.5
    Draw-BoxCenter $cx $nav_cy $nav_w $nav_h @("OutputNav") $true

    # Đường từ Step3_Reset: từ đáy Reset (1600) xuống đỉnh bên phải của OutputNav (cx + 50)
    $inReset_x = $cx + 50
    Draw-PolyArrowPath @(
        $cx, 1600,
        $cx, 1648,
        $inReset_x, 1648,
        $inReset_x, $navTop_y
    )

    # Đường Gom Phía Trái:
    # 1) Nhánh Chưa có (Chạy quán tính thuần) từ CheckData rẽ trái ra x = 80
    $bypass_x = 80
    $merge_y = 1665
    $inBypass_x = $cx - 50

    $chkLeft_x = $cx - ($dwCheck / 2) # 535
    Draw-PolyArrowPath @(
        $chkLeft_x, 652,
        $bypass_x, 652,
        $bypass_x, $merge_y,
        $inBypass_x, $merge_y,
        $inBypass_x, $navTop_y
    )
    Draw-TextLabel "Chưa có (Chạy quán tính thuần)" 200 636

    # 2) Từ Loại bỏ số đo lỗi: từ đáy khối (rej_cy + rej_h/2 = 950) đi thẳng xuống đường gom $merge_y
    Draw-LineSegment $rej_cx ($rej_cy + ($rej_h / 2)) $rej_cx $merge_y

    # ==================== KẾT THÚC ====================
    $navBottom_y = $nav_cy + ($nav_h / 2) # 1747.5
    Draw-ArrowStraight $cx $navBottom_y $cx 1810
    Draw-PillCenter $cx 1835 440 50 "Kết thúc chu kỳ, đợi nhịp ngắt tiếp theo"

    # Lưu định dạng PNG
    $bmp.Save($pngPath, [System.Drawing.Imaging.ImageFormat]::Png)

    # Lưu định dạng JPG chất lượng tối đa 98%
    $codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq "image/jpeg" }
    $encoderParams = [System.Drawing.Imaging.EncoderParameters]::new(1)
    $encoderParams.Param[0] = [System.Drawing.Imaging.EncoderParameter]::new([System.Drawing.Imaging.Encoder]::Quality, [long]98)
    $bmp.Save($jpgPath, $codec, $encoderParams)

    $g.Dispose()
    $bmp.Dispose()
    $brushBg.Dispose()
    $brushBox.Dispose()
    $brushSubg.Dispose()
    $brushText.Dispose()
    $brushSubgTitle.Dispose()
    $brushPill.Dispose()
    $brushLabelBg.Dispose()
    $penBox.Dispose()
    $penSubg.Dispose()
    $penPill.Dispose()
}

$darkPng  = Join-Path $PSScriptRoot "figure_luu_do_esekf_dark.png"
$darkJpg  = Join-Path $PSScriptRoot "figure_luu_do_esekf_dark.jpg"
$lightPng = Join-Path $PSScriptRoot "figure_luu_do_esekf_light.png"
$lightJpg = Join-Path $PSScriptRoot "figure_luu_do_esekf_light.jpg"

Build-FlowchartFinal $true  $darkJpg  $darkPng
Build-FlowchartFinal $false $lightJpg $lightPng

Write-Output "[HOAN TAT 100%] Da tao xong Figure chuan Mermaid cua User:"
Write-Output "1. Dark JPG : $darkJpg"
Write-Output "2. Dark PNG : $darkPng"
Write-Output "3. Light JPG: $lightJpg"
Write-Output "4. Light PNG: $lightPng"

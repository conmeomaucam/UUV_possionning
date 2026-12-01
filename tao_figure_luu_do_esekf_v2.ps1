# tao_figure_luu_do_esekf_v2.ps1
# Tạo Figure Lưu đồ thuật toán ES-EKF chuẩn đẹp 100% theo đúng Mermaid của User
# Không một công thức toán - Trực quan, sắc nét để chèn báo cáo Word (docx)

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Drawing

function Generate-Flowchart([bool]$isDark, [string]$jpgPath, [string]$pngPath) {
    # Kích thước rộng rãi, độ phân giải cao cho văn bản Word
    $w = 1200
    $h = 2020

    $bmp = [System.Drawing.Bitmap]::new($w, $h)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

    # Bảng màu
    if ($isDark) {
        $cBg         = [System.Drawing.Color]::FromArgb(28, 28, 30)       # Nền tối (#1c1c1e)
        $cBoxFill    = [System.Drawing.Color]::FromArgb(44, 44, 48)       # Khối (#2c2c30)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(85, 85, 95)       # Viền khối (#55555f)
        $cSubgFill   = [System.Drawing.Color]::FromArgb(20, 20, 22)       # Subgraph viền trong tối
        $cSubgBorder = [System.Drawing.Color]::FromArgb(60, 60, 66)       # Viền Subgraph
        $cText       = [System.Drawing.Color]::FromArgb(245, 245, 248)   # Chữ trắng rõ
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(160, 160, 172)   # Tiêu đề subgraph xám bạc
        $cLine       = [System.Drawing.Color]::FromArgb(130, 130, 142)   # Đường nối xám sáng
        $cPillFill   = [System.Drawing.Color]::FromArgb(44, 44, 48)
        $cPillBorder = [System.Drawing.Color]::FromArgb(95, 95, 105)
        $cLabelBg    = [System.Drawing.Color]::FromArgb(28, 28, 30)       # Nền che chữ trên đường
    } else {
        $cBg         = [System.Drawing.Color]::White
        $cBoxFill    = [System.Drawing.Color]::FromArgb(248, 249, 252)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(90, 95, 108)
        $cSubgFill   = [System.Drawing.Color]::FromArgb(253, 253, 255)
        $cSubgBorder = [System.Drawing.Color]::FromArgb(180, 185, 195)
        $cText       = [System.Drawing.Color]::FromArgb(20, 25, 35)
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(75, 80, 90)
        $cLine       = [System.Drawing.Color]::FromArgb(70, 75, 88)
        $cPillFill   = [System.Drawing.Color]::FromArgb(242, 244, 248)
        $cPillBorder = [System.Drawing.Color]::FromArgb(75, 80, 92)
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

    # Tô nền
    $g.FillRectangle($brushBg, 0, 0, $w, $h)

    # Fonts
    $fontNodeBold = [System.Drawing.Font]::new("Segoe UI", 11.5, [System.Drawing.FontStyle]::Bold)
    $fontNode     = [System.Drawing.Font]::new("Segoe UI", 11.0, [System.Drawing.FontStyle]::Regular)
    $fontSubg     = [System.Drawing.Font]::new("Segoe UI", 11.5, [System.Drawing.FontStyle]::Bold)
    $fontLabel    = [System.Drawing.Font]::new("Segoe UI", 9.8,  [System.Drawing.FontStyle]::Regular)

    $fmtC = [System.Drawing.StringFormat]::new()
    $fmtC.Alignment = [System.Drawing.StringAlignment]::Center
    $fmtC.LineAlignment = [System.Drawing.StringAlignment]::Center

    # --- HÀM VẼ KHỐI BO TRÒN (Node) ---
    function Draw-Box($x, $y, $bw, $bh, $lines, [bool]$boldFirst = $false) {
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
            $f = if ($boldFirst -and $i -eq 0) { $fontNodeBold } else { $fontNode }
            $g.DrawString($lines[$i], $f, $brushText, [float]($x + $bw/2), [float]($startY + $i * $lineH), $fmtC)
        }
    }

    # --- HÀM VẼ KHỐI OVAL (Stadium) ---
    function Draw-Pill($x, $y, $bw, $bh, $text) {
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = $bh / 2; $d = $rad * 2
        $path.AddArc([float]$x, [float]$y, [float]$d, [float]$d, 90, 180)
        $path.AddArc([float]($x + $bw - $d), [float]$y, [float]$d, [float]$d, 270, 180)
        $path.CloseFigure()
        $g.FillPath($brushPill, $path)
        $g.DrawPath($penPill, $path)
        $path.Dispose()
        $g.DrawString($text, $fontNode, $brushText, [float]($x + $bw/2), [float]($y + $bh/2), $fmtC)
    }

    # --- HÀM VẼ HÌNH THOI (Diamond Decision) ---
    function Draw-Diamond($cx, $cy, $dw, $dh, $lines) {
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

    # --- HÀM VẼ MŨI TÊN THẲNG ---
    function Draw-Arrow($x1, $y1, $x2, $y2) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $g.DrawLine($p, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
        $p.Dispose()
        $cap.Dispose()
    }

    # --- HÀM VẼ ĐƯỜNG ĐI GẤP KHÚC VỚI MŨI TÊN Ở ĐẦU CUỐI ---
    function Draw-PolyArrow($points) {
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

    # --- HÀM VẼ ĐƯỜNG THẲNG KHÔNG MŨI TÊN ---
    function Draw-LineSimple($x1, $y1, $x2, $y2) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        $g.DrawLine($p, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
        $p.Dispose()
    }

    # --- HÀM VẼ NHÃN TRÊN ĐƯỜNG ---
    function Draw-Label($text, $cx, $cy) {
        $sz = $g.MeasureString($text, $fontLabel)
        $pad = 4
        $rx = $cx - $sz.Width/2 - $pad
        $ry = $cy - $sz.Height/2 - $pad/2
        $rw = $sz.Width + $pad*2
        $rh = $sz.Height + $pad
        $g.FillRectangle($brushLabelBg, [float]$rx, [float]$ry, [float]$rw, [float]$rh)
        $g.DrawString($text, $fontLabel, $brushSubgTitle, [float]$cx, [float]$cy, $fmtC)
    }

    # ==================== TỌA ĐỘ BỐ CỤC ====================
    $cx = 640   # Trục chính của luồng dự báo & cập nhật (đẩy nhẹ sang phải để chừa đường bypass bên trái)

    # SUBGRAPH 1
    $sg1_x = 260; $sg1_y = 195; $sg1_w = 760; $sg1_h = 350
    $g.FillRectangle($brushSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawRectangle($penSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawString("BƯỚC 1: DỰ BÁO QUÁN TÍNH (Tần số cao 100 Hz)", $fontSubg, $brushSubgTitle, [float]($sg1_x + 20), [float]($sg1_y + 14))

    # SUBGRAPH 2
    $sg2_x = 260; $sg2_y = 745; $sg2_w = 760; $sg2_h = 585
    $g.FillRectangle($brushSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawRectangle($penSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawString("BƯỚC 2: CẬP NHẬT ĐO LƯỜNG (Tần số chậm 5 Hz)", $fontSubg, $brushSubgTitle, [float]($sg2_x + 20), [float]($sg2_y + 14))

    # SUBGRAPH 3
    $sg3_x = 260; $sg3_y = 1395; $sg3_w = 760; $sg3_h = 240
    $g.FillRectangle($brushSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawRectangle($penSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawString("BƯỚC 3: BƠM SAI SỐ & TÁI ĐẶT (Inject & Reset)", $fontSubg, $brushSubgTitle, [float]($sg3_x + 20), [float]($sg3_y + 14))

    # ==================== VẼ CÁC KHỐI THEO THỨ TỰ ====================
    # 1. Start
    Draw-Pill ($cx - 200) 35 400 45 "Bắt đầu chu kỳ trích mẫu (100 Hz)"
    Draw-Arrow $cx 80 $cx 110

    # 2. Đọc IMU
    Draw-Box ($cx - 250) 110 500 50 @("1. Đọc dữ liệu gia tốc & tốc độ góc từ IMU")
    Draw-Arrow $cx 160 $cx 230

    # 3. Bước 1: Khử Bias
    Draw-Box ($cx - 240) 230 480 50 @("• Khử sai số trôi (Bias) của cảm biến")
    Draw-Arrow $cx 280 $cx 310

    # 4. Bước 1: Tích phân INS
    Draw-Box ($cx - 275) 310 550 85 @(
        "• Tích phân quán tính (INS Mechanization):",
        "Tính Vị trí, Vận tốc, Góc hướng danh định"
    )
    Draw-Arrow $cx 395 $cx 425

    # 5. Bước 1: Lan truyền P
    Draw-Box ($cx - 260) 425 520 85 @(
        "• Lan truyền độ bất định",
        "(Ma trận hiệp phương sai P)"
    )
    Draw-Arrow $cx 510 $cx 600

    # 6. Kiểm tra dữ liệu ngoại vi mới (CheckData)
    Draw-Diamond $cx 650 360 100 @(
        "Có dữ liệu DVL / Độ sâu mới?",
        "(Chu kỳ 5 Hz)"
    )

    # Nhánh "CÓ" -> đi thẳng xuống BƯỚC 2
    Draw-Arrow $cx 700 $cx 775
    Draw-Label "Có" ($cx + 25) 725

    # 7. Bước 2: So sánh vận tốc
    Draw-Box ($cx - 275) 775 550 55 @("• So sánh vận tốc DVL / độ sâu thực tế với dự báo")
    Draw-Arrow $cx 830 $cx 860

    # 8. Bước 2: Kiểm tra chất lượng (Chi-Square / NIS)
    Draw-Diamond $cx 910 390 100 @(
        "Kiểm tra chất lượng đo?",
        "(Phát hiện mất đáy DVL, bọt khí)"
    )

    # Nhánh "ĐẠT CHUẨN" -> đi thẳng xuống Tính Kalman K
    Draw-Arrow $cx 960 $cx 1010
    Draw-Label "Đạt chuẩn" ($cx + 42) 980

    # Nhánh "BỊ LỖI / MẤT ĐÁY" -> rẽ sang trái vào Loại bỏ số đo
    Draw-Arrow ($cx - 195) 910 440 910
    Draw-Label "Bị lỗi / Mất đáy" 495 890

    # Khối Loại bỏ số đo lỗi
    $rej_x = 280; $rej_y = 875; $rej_w = 160; $rej_h = 70
    Draw-Box $rej_x $rej_y $rej_w $rej_h @("Loại bỏ số đo lỗi", "(Chống phân kỳ bộ lọc)")

    # 9. Bước 2: Tính toán Kalman K
    Draw-Box ($cx - 275) 1010 550 55 @("• Tính toán trọng số tối ưu (Hệ số khuếch đại Kalman K)")
    Draw-Arrow $cx 1065 $cx 1095

    # 10. Bước 2: Ước lượng sai số dẫn đường + Boresight + Scale
    Draw-Box ($cx - 300) 1095 600 85 @(
        "• Ước lượng sai số dẫn đường,",
        "Góc lệch Boresight 3 trục và Hệ số tỷ lệ DVL"
    )
    Draw-Arrow $cx 1180 $cx 1210

    # 11. Bước 2: Thu hẹp P
    Draw-Box ($cx - 250) 1210 500 55 @("• Thu hẹp ma trận độ bất định P")
    Draw-Arrow $cx 1265 $cx 1420

    # 12. Bước 3: Bơm sai số (Inject)
    Draw-Box ($cx - 310) 1420 620 90 @(
        "• Hiệu chỉnh bù sai số vào Vị trí, Vận tốc, Góc hướng",
        "• Bù sai số góc lệch Boresight & Hệ số tỷ lệ DVL"
    )
    Draw-Arrow $cx 1510 $cx 1540

    # 13. Bước 3: Tái đặt vector sai số về 0 (Reset)
    Draw-Box ($cx - 230) 1540 460 55 @("• Tái đặt vector sai số về 0 (Reset)")

    # ==================== ĐƯỜNG ĐI ĐẾN OutputNav ====================
    # OutputNav Box
    $nav_w = 400; $nav_h = 55
    $nav_x = $cx - ($nav_w / 2); $nav_y = 1710
    Draw-Box $nav_x $nav_y $nav_w $nav_h @("OutputNav") $true

    # Đường 1: Từ Step3_Reset đi thẳng xuống OutputNav (phía bên phải đỉnh OutputNav)
    $inReset_x = $cx + 50
    Draw-PolyArrow @(
        $cx, 1595,
        $cx, 1650,
        $inReset_x, 1650,
        $inReset_x, $nav_y
    )

    # Đường 2: Nhánh "Chưa có (Chạy quán tính thuần)" từ CheckData (x=640-180=460) rẽ trái ra x=110
    $bypass_x = 110
    $merge_y = 1665
    $inBypass_x = $cx - 50

    # Nhãn trên đường nhánh Chưa có
    Draw-PolyArrow @(
        ($cx - 180), 650,
        $bypass_x, 650,
        $bypass_x, $merge_y,
        $inBypass_x, $merge_y,
        $inBypass_x, $nav_y
    )
    Draw-Label "Chưa có (Chạy quán tính thuần)" 200 635

    # Đường 3: Từ Loại bỏ số đo lỗi đi xuống chạm vào đường gom ở $merge_y
    $rej_cx = $rej_x + ($rej_w / 2) # 360
    Draw-LineSimple $rej_cx ($rej_y + $rej_h) $rej_cx $merge_y

    # ==================== KẾT THÚC ====================
    Draw-Arrow $cx ($nav_y + $nav_h) $cx 1840
    Draw-Pill ($cx - 220) 1840 440 50 "Kết thúc chu kỳ, đợi nhịp ngắt tiếp theo"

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

Generate-Flowchart $true  $darkJpg  $darkPng
Generate-Flowchart $false $lightJpg $lightPng

Write-Output "[HOAN TAT XUAT SAC] Da tao xong 4 file Figure:"
Write-Output "1. Dark JPG : $darkJpg"
Write-Output "2. Dark PNG : $darkPng"
Write-Output "3. Light JPG: $lightJpg"
Write-Output "4. Light PNG: $lightPng"


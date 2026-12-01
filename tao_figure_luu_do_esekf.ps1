# tao_figure_luu_do_esekf.ps1
# Tạo Figure lưu đồ thuật toán ES-EKF: HOÀN TOÀN KHÔNG CÓ CÔNG THỨC TOÁN
# Chuẩn trực quan cho Lãnh đạo và Báo cáo nghiệm thu

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Drawing

function Build-FlowchartImage([bool]$isDark, [string]$outputPathJpg, [string]$outputPathPng) {
    $w = 1200
    $h = 1950

    $bmp = [System.Drawing.Bitmap]::new($w, $h)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

    # Bảng màu
    if ($isDark) {
        $cBg         = [System.Drawing.Color]::FromArgb(26, 26, 28)       # Nền đen xám
        $cBoxFill    = [System.Drawing.Color]::FromArgb(38, 38, 42)       # Hộp xám đậm
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(75, 75, 82)       # Viền mỏng
        $cSubgFill   = [System.Drawing.Color]::FromArgb(20, 20, 22)       # Subgraph tối hơn
        $cSubgBorder = [System.Drawing.Color]::FromArgb(55, 55, 60)       # Viền subgraph
        $cText       = [System.Drawing.Color]::FromArgb(240, 240, 242)   # Chữ trắng rõ
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(155, 155, 165)   # Tiêu đề subgraph xám
        $cLine       = [System.Drawing.Color]::FromArgb(110, 110, 120)   # Đường nối xám
        $cPillFill   = [System.Drawing.Color]::FromArgb(38, 38, 42)
        $cPillBorder = [System.Drawing.Color]::FromArgb(90, 90, 100)
    } else {
        $cBg         = [System.Drawing.Color]::White
        $cBoxFill    = [System.Drawing.Color]::FromArgb(248, 249, 251)
        $cBoxBorder  = [System.Drawing.Color]::FromArgb(80, 85, 95)
        $cSubgFill   = [System.Drawing.Color]::FromArgb(252, 252, 254)
        $cSubgBorder = [System.Drawing.Color]::FromArgb(165, 170, 180)
        $cText       = [System.Drawing.Color]::FromArgb(20, 25, 35)
        $cSubgTitle  = [System.Drawing.Color]::FromArgb(85, 90, 100)
        $cLine       = [System.Drawing.Color]::FromArgb(65, 70, 80)
        $cPillFill   = [System.Drawing.Color]::FromArgb(240, 242, 246)
        $cPillBorder = [System.Drawing.Color]::FromArgb(60, 65, 75)
    }

    $brushBg         = [System.Drawing.SolidBrush]::new($cBg)
    $brushBox        = [System.Drawing.SolidBrush]::new($cBoxFill)
    $brushSubg       = [System.Drawing.SolidBrush]::new($cSubgFill)
    $brushText       = [System.Drawing.SolidBrush]::new($cText)
    $brushSubgTitle  = [System.Drawing.SolidBrush]::new($cSubgTitle)
    $brushPill       = [System.Drawing.SolidBrush]::new($cPillFill)

    $penBox          = [System.Drawing.Pen]::new($cBoxBorder, 1.8)
    $penSubg         = [System.Drawing.Pen]::new($cSubgBorder, 1.6)
    $penPill         = [System.Drawing.Pen]::new($cPillBorder, 1.8)

    # Nền
    $g.FillRectangle($brushBg, 0, 0, $w, $h)

    # Font chữ
    $fontNodeBold = [System.Drawing.Font]::new("Segoe UI", 11.5, [System.Drawing.FontStyle]::Bold)
    $fontNode     = [System.Drawing.Font]::new("Segoe UI", 11.0, [System.Drawing.FontStyle]::Regular)
    $fontSubg     = [System.Drawing.Font]::new("Segoe UI", 11.5, [System.Drawing.FontStyle]::Bold)
    $fontLabel    = [System.Drawing.Font]::new("Segoe UI", 9.5, [System.Drawing.FontStyle]::Regular)

    $fmtC = [System.Drawing.StringFormat]::new()
    $fmtC.Alignment = [System.Drawing.StringAlignment]::Center
    $fmtC.LineAlignment = [System.Drawing.StringAlignment]::Center

    # Hàm vẽ khối hộp bo tròn (Node chuẩn Mermaid)
    function Draw-NodeLocal($x, $y, $bw, $bh, $lines, [bool]$boldHeader = $false) {
        $path = [System.Drawing.Drawing2D.GraphicsPath]::new()
        $rad = 6; $d = $rad * 2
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
            $f = if ($boldHeader -and $i -eq 0) { $fontNodeBold } else { $fontNode }
            $g.DrawString($lines[$i], $f, $brushText, [float]($x + $bw/2), [float]($startY + $i * $lineH), $fmtC)
        }
    }

    # Hàm vẽ khối Oval/Stadium (Start / End)
    function Draw-StadiumLocal($x, $y, $bw, $bh, $text) {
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

    # Hàm vẽ hình thoi (Decision)
    function Draw-DecisionLocal($cx, $cy, $dw, $dh, $lines) {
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

    # Hàm vẽ mũi tên
    function Draw-ArrowLocal($x1, $y1, $x2, $y2) {
        $p = [System.Drawing.Pen]::new($cLine, 2.0)
        $cap = [System.Drawing.Drawing2D.AdjustableArrowCap]::new(5, 5)
        $p.CustomEndCap = $cap
        $g.DrawLine($p, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
        $p.Dispose()
        $cap.Dispose()
    }

    # Đường gấp khúc có mũi tên ở đoạn cuối
    function Draw-OrthogonalArrowLocal($points) {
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

    # ==================== KHUNG BAO SUBGRAPH ====================
    $sg1_x = 210; $sg1_y = 195; $sg1_w = 780; $sg1_h = 350
    $g.FillRectangle($brushSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawRectangle($penSubg, $sg1_x, $sg1_y, $sg1_w, $sg1_h)
    $g.DrawString("BƯỚC 1: DỰ BÁO QUÁN TÍNH (PREDICTION - 100 Hz)", $fontSubg, $brushSubgTitle, [float]($sg1_x + 20), [float]($sg1_y + 14))

    $sg2_x = 210; $sg2_y = 745; $sg2_w = 780; $sg2_h = 575
    $g.FillRectangle($brushSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawRectangle($penSubg, $sg2_x, $sg2_y, $sg2_w, $sg2_h)
    $g.DrawString("BƯỚC 2: CẬP NHẬT ĐO LƯỜNG (UPDATE - 5 Hz)", $fontSubg, $brushSubgTitle, [float]($sg2_x + 20), [float]($sg2_y + 14))

    $sg3_x = 210; $sg3_y = 1380; $sg3_w = 780; $sg3_h = 245
    $g.FillRectangle($brushSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawRectangle($penSubg, $sg3_x, $sg3_y, $sg3_w, $sg3_h)
    $g.DrawString("BƯỚC 3: BƠM SAI SỐ & TÁI ĐẶT (Inject & Reset)", $fontSubg, $brushSubgTitle, [float]($sg3_x + 20), [float]($sg3_y + 14))

    # ==================== VẼ CÁC KHỐI NODE ====================
    $cx = 600  # Trục giữa

    # 1. Start
    Draw-StadiumLocal ($cx - 210) 35 420 45 "Bắt đầu chu kỳ trích mẫu (100 Hz)"
    Draw-ArrowLocal $cx 80 $cx 110

    # 2. Đọc IMU
    Draw-NodeLocal ($cx - 240) 110 480 50 @("1. Đọc dữ liệu gia tốc & vận tốc góc từ IMU")
    Draw-ArrowLocal $cx 160 $cx 230

    # 3. Bước 1 - Bù Bias
    Draw-NodeLocal ($cx - 240) 230 480 50 @("• Khử sai số trôi (Bias) của cảm biến")
    Draw-ArrowLocal $cx 280 $cx 310

    # 4. Bước 1 - Tích phân quán tính INS
    Draw-NodeLocal ($cx - 275) 310 550 85 @(
        "• Tích phân quán tính (INS Mechanization):",
        "Tính toán Vị trí, Vận tốc, Góc hướng danh định"
    )
    Draw-ArrowLocal $cx 395 $cx 425

    # 5. Bước 1 - Lan truyền độ bất định
    Draw-NodeLocal ($cx - 260) 425 520 85 @(
        "• Lan truyền độ bất định",
        "(Ma trận hiệp phương sai P)"
    )
    Draw-ArrowLocal $cx 510 $cx 605

    # 6. Kiểm tra dữ liệu mới (Diamond)
    Draw-DecisionLocal $cx 650 340 90 @(
        "Có dữ liệu DVL / Độ sâu mới?",
        "(Chu kỳ 5 Hz)"
    )

    # Nhánh KHÔNG (Chạy quán tính thuần -> rẽ sang trái nối thẳng xuống OutputNav)
    Draw-OrthogonalArrowLocal @(
        ($cx - 170), 650,
        100, 650,
        100, 1715,
        ($cx - 160), 1715
    )
    $g.DrawString("Chưa có (Chạy quán tính thuần)", $fontLabel, $brushSubgTitle, [float]110, [float]630)

    # Nhánh CÓ
    Draw-ArrowLocal $cx 695 $cx 775
    $g.DrawString("Có", $fontLabel, $brushSubgTitle, [float]($cx + 10), [float]725)

    # 7. Bước 2 - So sánh đo lường
    Draw-NodeLocal ($cx - 275) 775 550 55 @("• So sánh vận tốc DVL / độ sâu thực tế với dự báo")
    Draw-ArrowLocal $cx 830 $cx 860

    # 8. Bước 2 - Kiểm tra chất lượng (Diamond)
    Draw-DecisionLocal $cx 910 380 100 @(
        "Kiểm tra chất lượng đo?",
        "(Phát hiện mất đáy DVL, bọt khí)"
    )

    # Nhánh BỊ LỖI (Vượt ngưỡng)
    Draw-ArrowLocal ($cx - 190) 910 375 910
    $g.DrawString("Bị lỗi / Mất đáy", $fontLabel, $brushSubgTitle, [float]385, [float]890)

    Draw-NodeLocal 225 875 150 70 @("Loại bỏ số đo lỗi", "(Chống phân kỳ", "bộ lọc)")

    # Nối từ Loại bỏ số đo xuống OutputNav
    Draw-OrthogonalArrowLocal @(
        300, 945,
        300, 1715,
        ($cx - 160), 1715
    )

    # Nhánh ĐẠT CHUẨN
    Draw-ArrowLocal $cx 960 $cx 1010
    $g.DrawString("Đạt chuẩn", $fontLabel, $brushSubgTitle, [float]($cx + 10), [float]980)

    # 9. Bước 2 - Trọng số Kalman
    Draw-NodeLocal ($cx - 275) 1010 550 55 @("• Tính toán trọng số tối ưu (Hệ số khuếch đại Kalman K)")
    Draw-ArrowLocal $cx 1065 $cx 1095

    # 10. Bước 2 - Ước lượng sai số
    Draw-NodeLocal ($cx - 300) 1095 600 85 @(
        "• Ước lượng sai số dẫn đường,",
        "Góc lệch Boresight 3 trục và Hệ số tỷ lệ DVL"
    )
    Draw-ArrowLocal $cx 1180 $cx 1210

    # 11. Bước 2 - Thu hẹp P
    Draw-NodeLocal ($cx - 250) 1210 500 55 @("• Thu hẹp ma trận độ bất định P")
    Draw-ArrowLocal $cx 1265 $cx 1410

    # 12. Bước 3 - Bơm sai số
    Draw-NodeLocal ($cx - 310) 1410 620 90 @(
        "• Hiệu chỉnh bù sai số vào Vị trí, Vận tốc, Góc hướng",
        "• Bù sai số góc lệch Boresight & Hệ số tỷ lệ DVL"
    )
    Draw-ArrowLocal $cx 1500 $cx 1530

    # 13. Bước 3 - Reset
    Draw-NodeLocal ($cx - 225) 1530 450 50 @("• Tái đặt vector sai số về 0 (Reset)")
    Draw-ArrowLocal $cx 1580 $cx 1680

    # 14. OutputNav
    Draw-NodeLocal ($cx - 250) 1680 500 70 @(
        "OutputNav",
        "Xuất dữ liệu dẫn đường chuẩn xác cho hệ thống lái tàu REMUS 100"
    ) $true
    Draw-ArrowLocal $cx 1750 $cx 1800

    # 15. End
    Draw-StadiumLocal ($cx - 200) 1800 400 45 "Kết thúc chu kỳ, đợi nhịp ngắt tiếp theo"

    # Lưu file PNG
    $bmp.Save($outputPathPng, [System.Drawing.Imaging.ImageFormat]::Png)

    # Lưu file JPG chất lượng 95%
    $codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq "image/jpeg" }
    $encoderParams = [System.Drawing.Imaging.EncoderParameters]::new(1)
    $encoderParams.Param[0] = [System.Drawing.Imaging.EncoderParameter]::new([System.Drawing.Imaging.Encoder]::Quality, [long]95)
    $bmp.Save($outputPathJpg, $codec, $encoderParams)

    $g.Dispose()
    $bmp.Dispose()
    $brushBg.Dispose()
    $brushBox.Dispose()
    $brushSubg.Dispose()
    $brushText.Dispose()
    $brushSubgTitle.Dispose()
    $brushPill.Dispose()
    $penBox.Dispose()
    $penSubg.Dispose()
    $penPill.Dispose()
}

# Xuất bản Dark Mode
$darkPng = Join-Path $PSScriptRoot "figure_luu_do_esekf_dark.png"
$darkJpg = Join-Path $PSScriptRoot "figure_luu_do_esekf_dark.jpg"
Build-FlowchartImage $true $darkJpg $darkPng

# Xuất bản Light Mode
$lightPng = Join-Path $PSScriptRoot "figure_luu_do_esekf_light.png"
$lightJpg = Join-Path $PSScriptRoot "figure_luu_do_esekf_light.jpg"
Build-FlowchartImage $false $lightJpg $lightPng

Write-Output "[HOAN TAT 100%] Da tao xong 4 file Figure KHONG CONG THUC TOAN:"
Write-Output "  1. Dark JPG : $darkJpg"
Write-Output "  2. Dark PNG : $darkPng"
Write-Output "  3. Light JPG: $lightJpg"
Write-Output "  4. Light PNG: $lightPng"

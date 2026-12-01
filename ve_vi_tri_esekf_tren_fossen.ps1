Add-Type -AssemblyName System.Drawing

$srcPath = 'C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3\.user_uploaded\media_1794455159284_59b3a2bb.png'
$src = [System.Drawing.Bitmap]::FromFile($srcPath)

# High-resolution extended canvas (height = 800, width = 1080)
$width = 1080
$height = 800
$bmp = New-Object System.Drawing.Bitmap($width, $height)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
$g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic

# Background: Clean White
$g.Clear([System.Drawing.Color]::White)

# Draw original Fossen diagram at top (x=28, y=48, w=1024, h=396)
$g.DrawImage($src, 28, 48, 1024, 396)

# Fonts
$fontHeader = New-Object System.Drawing.Font('Segoe UI', 12, [System.Drawing.FontStyle]::Bold)
$fontSub = New-Object System.Drawing.Font('Segoe UI', 9.5, [System.Drawing.FontStyle]::Bold)
$fontText = New-Object System.Drawing.Font('Segoe UI', 8.5, [System.Drawing.FontStyle]::Regular)
$fontTextBold = New-Object System.Drawing.Font('Segoe UI', 8.5, [System.Drawing.FontStyle]::Bold)
$fontNote = New-Object System.Drawing.Font('Segoe UI', 8, [System.Drawing.FontStyle]::Italic)
$fontCut = New-Object System.Drawing.Font('Segoe UI', 8, [System.Drawing.FontStyle]::Bold)

# Top Banner
$brushBanner = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(236, 243, 255))
$penBorder = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(160, 190, 230), 1.5)
$g.FillRectangle($brushBanner, 28, 8, 1024, 32)
$g.DrawRectangle($penBorder, 28, 8, 1024, 32)
$brushDark = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(20, 35, 60))
$g.DrawString('VỊ TRÍ KHỐI CẢM BIẾN & BỘ ƯỚC LƯỢNG ES-EKF TÁC ĐỘNG VÀO MÔ HÌNH REMUS 100 CỦA FOSSEN', $fontHeader, $brushDark, 120, 14)

# Red crosses and highlight on the old ideal feedback lines
$penRedCross = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(220, 30, 30), 2.5)
$brushRedText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(210, 20, 20))
$brushRedBg = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(255, 235, 235))

# Top feedback cut (q, r lines) - shifted above lines so no overlap
$g.FillRectangle($brushRedBg, 310, 52, 230, 22)
$g.DrawRectangle($penRedCross, 310, 52, 230, 22)
$g.DrawString('NGẮT ĐƯỜNG LÝ TƯỞNG CŨ (q, r)', $fontCut, $brushRedText, 316, 56)
$g.DrawLine($penRedCross, 515, 54, 531, 70)
$g.DrawLine($penRedCross, 531, 54, 515, 70)

# Bottom feedback cut (psi, theta, z lines) - shifted so no overlap
$g.FillRectangle($brushRedBg, 235, 352, 260, 22)
$g.DrawRectangle($penRedCross, 235, 352, 260, 22)
$g.DrawString('NGẮT ĐƯỜNG LÝ TƯỞNG CŨ (psi, theta, z)', $fontCut, $brushRedText, 240, 356)
$g.DrawLine($penRedCross, 470, 354, 486, 370)
$g.DrawLine($penRedCross, 486, 354, 470, 370)

# --- NEW BLOCK 1: SENSOR SUITE (Right Bottom) ---
$rectSens = New-Object System.Drawing.Rectangle(580, 465, 465, 145)
$brushSens = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(235, 245, 255))
$penSens = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(0, 110, 200), 2.5)
$g.FillRectangle($brushSens, $rectSens)
$g.DrawRectangle($penSens, $rectSens)

$brushSensTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(0, 80, 160))
$g.DrawString('1. CỤM CẢM BIẾN DẪN ĐƯỜNG (Sensor Suite & Fault Injection)', $fontSub, $brushSensTitle, 592, 472)
$strSensBody = "• Trạng thái nhận: x_phys (12 biến trạng thái thực tế từ thanh Bus REMUS 100)
• Cấy sai số vật lý thực tế ngoài biển:
   - Góc lệch lắp đặt Boresight DVL: Roll = +1.5 deg, Pitch = -2.0 deg, Yaw = +3.0 deg
   - Sai số hệ số tỉ lệ thang đo DVL (Scale Factor): +1.5%
   - Độ lệch tâm cơ khí (Lever-arm): [0.5, -0.1, 0.2] m
   - Trôi con quay/gia tốc kế IMU, nhiễu từ trường vỏ tàu, áp suất đo sâu
• Xuất 6 luồng đo thô: IMU (100Hz), DVL (10Hz), Mag (20Hz), Depth (10Hz)"
$g.DrawString($strSensBody, $fontText, $brushDark, 592, 495)

# --- NEW BLOCK 2: ES-EKF ESTIMATOR (Left Bottom) ---
$rectEkf = New-Object System.Drawing.Rectangle(40, 465, 465, 145)
$brushEkf = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(255, 248, 230))
$penEkf = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(220, 130, 0), 2.5)
$g.FillRectangle($brushEkf, $rectEkf)
$g.DrawRectangle($penEkf, $rectEkf)

$brushEkfTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(180, 90, 0))
$g.DrawString('2. BỘ ƯỚC LƯỢNG ES-EKF 19 TRẠNG THÁI (State & Boresight Estimator)', $fontSub, $brushEkfTitle, 50, 472)
$strEkfBody = "• Đầu vào: 6 luồng dữ liệu đo thô bị méo từ Cụm cảm biến
• Thuật toán lọc thích nghi Error-State Kalman Filter:
   - Dự báo động học quán tính nhanh ở tần số cơ sở 100 Hz
   - Cập nhật hiệu chỉnh đa cảm biến DVL, Depth, Compass, USBL
• Ước lượng liên tục:
   - Trạng thái sạch cho bộ điều khiển: psi_est, r_est, theta_est, q_est, z_est
   - 3 góc lệch Boresight [alpha, beta, gamma] và Hệ số tỷ lệ DVL delta_K"
$g.DrawString($strEkfBody, $fontText, $brushDark, 50, 495)

# --- NEW MONITORING SCOPES (Bottom Left/Center) ---
# Scope 1: Boresight
$rectScp1 = New-Object System.Drawing.Rectangle(40, 630, 245, 145)
$brushScp1 = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(246, 238, 255))
$penScp1 = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(140, 50, 200), 2)
$g.FillRectangle($brushScp1, $rectScp1)
$g.DrawRectangle($penScp1, $rectScp1)
$brushScp1Title = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(110, 20, 170))
$g.DrawString('SCOPE: Ước lượng Góc Boresight', $fontSub, $brushScp1Title, 48, 638)
$strScp1Body = "Theo dõi hội tụ trực tuyến:
• Roll Boresight -> +1.50 deg
• Pitch Boresight -> -2.00 deg
• Yaw Boresight -> +3.00 deg
• Thời gian hội tụ ổn định: < 150 s"
$g.DrawString($strScp1Body, $fontText, $brushDark, 48, 662)

# Scope 2: Scale Factor
$rectScp2 = New-Object System.Drawing.Rectangle(305, 630, 200, 145)
$brushScp2 = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(235, 255, 242))
$penScp2 = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(20, 150, 70), 2)
$g.FillRectangle($brushScp2, $rectScp2)
$g.DrawRectangle($penScp2, $rectScp2)
$brushScp2Title = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(10, 120, 50))
$g.DrawString('SCOPE: Hệ số tỷ lệ DVL (%)', $fontSub, $brushScp2Title, 314, 638)
$strScp2Body = "Theo dõi hội tụ trực tuyến:
• Scale Factor Error -> +1.50%
• Tự động hiệu chuẩn ngay
  trong quá trình bám quỹ đạo
• Sai số sau hội tụ: < 0.05%"
$g.DrawString($strScp2Body, $fontText, $brushDark, 314, 662)

# Summary / Flow Note Box (Bottom Right)
$rectNote = New-Object System.Drawing.Rectangle(525, 630, 520, 145)
$brushNote = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(255, 250, 240))
$penNote = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(200, 150, 50), 1.5)
$g.FillRectangle($brushNote, $rectNote)
$g.DrawRectangle($penNote, $rectNote)
$brushNoteTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(160, 90, 0))
$g.DrawString('NGUYÊN LÝ VÒNG ĐIỀU KHIỂN KHÉP KÍN (CLOSED-LOOP)', $fontSub, $brushNoteTitle, 535, 638)
$strNoteBody = "1. Tàu REMUS 100 chuyển động vật lý thực -> Cụm Cảm biến cấy lỗi.
2. Dữ liệu lỗi đi vào ES-EKF -> ES-EKF lọc nhiễu & ước lượng Boresight.
3. Trạng thái ước lượng sạch cấp ngược lại cho Autopilot lái tàu.
==> Khẳng định hệ thống chạy thực tế, không dùng 'mắt thần' lý tưởng!"
$g.DrawString($strNoteBody, $fontText, $brushDark, 535, 662)

# --- CONNECTING ARROWS ---
$penBlueArrow = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(0, 120, 215), 3)
$penBlueArrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(5, 5)

$penOrangeArrow = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(230, 100, 0), 3)
$penOrangeArrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(5, 5)

$penGreenArrow = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(30, 160, 50), 3)
$penGreenArrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(5, 5)

# Arrow 1: From Demux bus down to Sensor Suite (around x=825, y=370 down to y=463)
$g.DrawLine($penBlueArrow, 825, 370, 825, 463)
$brushBlueText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(0, 90, 180))
$g.DrawString('x_phys (12 trạng thái thực)', $fontCut, $brushBlueText, 835, 410)

# Arrow 2: From Sensor Suite to ES-EKF (from x=580 to x=508 at y=538)
$brushOrangeText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(200, 80, 0))
$g.DrawLine($penOrangeArrow, 580, 538, 508, 538)
$g.DrawString('6 luồng đo thô', $fontCut, $brushOrangeText, 510, 516)

# Arrow 3: From ES-EKF up to Autopilots (around x=185, y=465 up to y=380)
$g.DrawLine($penGreenArrow, 185, 465, 185, 380)
$brushGreenText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(20, 130, 40))
$g.DrawString('Trạng thái ước lượng sạch', $fontCut, $brushGreenText, 195, 405)
$g.DrawString('(psi, r, theta, q, z)', $fontNote, $brushGreenText, 195, 420)

# Arrow 4 & 5: From ES-EKF down to Scopes
$penPurpArrow = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(140, 50, 200), 2.5)
$penPurpArrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(4, 4)
$g.DrawLine($penPurpArrow, 160, 610, 160, 628)

$penDarkGrnArrow = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(20, 150, 70), 2.5)
$penDarkGrnArrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(4, 4)
$g.DrawLine($penDarkGrnArrow, 405, 610, 405, 628)

# Save images
$bmp.Save('figure_fossen_esekf_injection_light.jpg', [System.Drawing.Imaging.ImageFormat]::Jpeg)
$bmp.Save('figure_fossen_esekf_injection_light.png', [System.Drawing.Imaging.ImageFormat]::Png)

# Also copy to brain artifacts
$artDir = 'C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3'
Copy-Item 'figure_fossen_esekf_injection_light.jpg' "$artDir\figure_fossen_esekf_injection_light.jpg" -Force
Copy-Item 'figure_fossen_esekf_injection_light.png' "$artDir\figure_fossen_esekf_injection_light.png" -Force

$g.Dispose()
$bmp.Dispose()
$src.Dispose()
Write-Output 'Image generated successfully'

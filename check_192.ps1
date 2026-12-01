$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
Write-Host "Offset 192..210:"
for ($i=188; $i -lt 210; $i++) {
    Write-Host ("{0:X2} " -f $bytes[$i]) -NoNewline
}
Write-Host ""
$dataType = [System.BitConverter]::ToUInt32($bytes, 192)
$numBytes = [System.BitConverter]::ToUInt32($bytes, 196)
Write-Host "At 192: dataType = $dataType, numBytes = $numBytes"


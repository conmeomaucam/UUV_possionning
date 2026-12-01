$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
Write-Host "Bytes 128..144:"
for ($i=128; $i -lt 148; $i++) {
    Write-Host ("{0:X2} " -f $bytes[$i]) -NoNewline
}
Write-Host ""
$dataType = [System.BitConverter]::ToUInt32($bytes, 128)
$numBytes = [System.BitConverter]::ToUInt32($bytes, 132)
Write-Host "dataType = $dataType, numBytes = $numBytes"


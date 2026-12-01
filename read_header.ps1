$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
$header = [System.Text.Encoding]::ASCII.GetString($bytes[0..127])
Write-Output $header


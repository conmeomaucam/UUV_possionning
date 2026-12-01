Add-Type -AssemblyName System.IO.Compression.FileSystem

$slxPath = "C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\AUV_simulation\MSS\SIMULINK\mssSimulinkDemos\demoNPSAUV.slx"
if (Test-Path $slxPath) {
    $zip = [System.IO.Compression.ZipFile]::OpenRead($slxPath)
    Write-Output "=== demoNPSAUV.slx entries ==="
    foreach ($entry in $zip.Entries | Select-Object -First 15) {
        Write-Output $entry.FullName
    }
    $zip.Dispose()
}


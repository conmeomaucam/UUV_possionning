$logPath = "C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3\.system_generated\logs\transcript.jsonl"
$lines = Get-Content -Path $logPath -Tail 250
foreach ($line in $lines) {
    if ($line.Contains("BƯỚC 1: DỰ BÁO") -or $line.Contains("flowchart TD")) {
        $json = ConvertFrom-Json $line
        if ($json.content -match '```mermaid') {
            [IO.File]::WriteAllText("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\extracted_mermaid.txt", $json.content, [System.Text.Encoding]::UTF8)
            Write-Output "Found step $($json.step_index)"
            break
        }
    }
}

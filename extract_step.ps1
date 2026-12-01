$text = [System.IO.File]::ReadAllText("C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3\.system_generated\logs\transcript.jsonl", [System.Text.Encoding]::UTF8)
$idx = $text.IndexOf("Kiểm tra chất lượng đo")
$start = [Math]::Max(0, $idx - 1500)
$len = [Math]::Min(3000, $text.Length - $start)
[System.IO.File]::WriteAllText("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\full_mermaid_raw.txt", $text.Substring($start, $len), [System.Text.Encoding]::UTF8)
Write-Output "Done"

$lines = Get-Content -Path "C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3\.system_generated\logs\transcript.jsonl" -Tail 40
foreach ($l in $lines) {
    $j = ConvertFrom-Json $l
    if ($j.type -eq "USER_INPUT") {
        Write-Output "Step: $($j.step_index), Content: $($j.content), Media: $($j.media | ConvertTo-Json)"
    }
}

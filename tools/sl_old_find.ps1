# Find which of the SL_OLD hardware changes keeps a guest from booting.
#
# Runs the emulator once per change with every other change rolled back
# (SL_OLD=all,-NAME): when a run does not reach drawing (the home menu),
# NAME's new behaviour is what breaks the boot. Each run is stopped after
# -Seconds; a stopped run saves no writes (saved_writes.bin is untouched).
#
#   powershell -ExecutionPolicy Bypass -File tools\sl_old_find.ps1 -Seconds 150 -Emu "rcm fusee_dev.bin --boot0 ... --dev --window"
#
# (Leave out --sd-writable: the SD image would be written by every run.)
param(
    [int]$Seconds = 150,
    # Only these changes (comma separated), e.g. -Only DISPLAY_IRQ,DISPLAY_POWER
    [string]$Only = "",
    # Leave out the check run (everything rolled back).
    [switch]$NoCheck,
    [int]$MinDraws = 500,
    [string]$Exe = "target\dist\switch-lle.exe",
    # The emulator's arguments, in one string (paths without spaces).
    [Parameter(Mandatory = $true)][string]$Emu
)
$EmuArgs = $Emu -split '\s+' | Where-Object { $_ -ne "" }

$names = "HALT", "TMR", "CAR", "I2C", "PMC", "DISPLAY_IRQ", "DISPLAY_POWER", "FUSES", "SPI", "GIC", "UART", "DCZID"
if ($Only) { $names = $Only -split ',' | ForEach-Object { $_.Trim().ToUpper() } | Where-Object { $_ } }
New-Item -ItemType Directory -Force -Path sl_old_runs | Out-Null

function Run-One([string]$old, [string]$tag) {
    $log = "sl_old_runs\$tag.log"
    $all = @("SL_OLD=$old") + $EmuArgs
    $p = Start-Process -FilePath $Exe -ArgumentList $all -PassThru -NoNewWindow `
        -RedirectStandardError $log -RedirectStandardOutput "sl_old_runs\$tag.out"
    if (-not $p.WaitForExit($Seconds * 1000)) { $p.Kill(); $p.WaitForExit() }
    $draws = 0
    foreach ($m in Select-String -Path $log -Pattern '^\[gpu  \] (\d+) draws') {
        $n = [int]$m.Matches[0].Groups[1].Value
        if ($n -gt $draws) { $draws = $n }
    }
    $last = Select-String -Path $log -Pattern '^\[prog \]' | Select-Object -Last 1
    [pscustomobject]@{ Run = $tag; Booted = ($draws -ge $MinDraws); MostDraws5s = $draws; Last = if ($last) { $last.Line.Substring(0, [Math]::Min(80, $last.Line.Length)) } else { "" } }
}

$results = @()
if (-not $NoCheck) {
    Write-Host "Check run: everything old (should boot)"
    $results += Run-One "ALL" "all-old"
    $results[-1] | Format-Table -AutoSize | Out-String | Write-Host
}
foreach ($n in $names) {
    Write-Host "Run: everything old but $n"
    $results += Run-One "ALL,-$n" "new-$n"
    $results[-1] | Format-Table -AutoSize | Out-String | Write-Host
}
Write-Host "`nResults (Booted = False: that change breaks the boot):"
$results | Format-Table -AutoSize
$results | Format-Table -AutoSize | Out-String -Width 200 | Set-Content sl_old_runs\results.txt

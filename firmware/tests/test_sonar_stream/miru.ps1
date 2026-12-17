# test_sonar_stream を書き込んだ Arduino の距離を流し続けて表示し、
# ラベルを打って Enter したときの値を CSV に保存する
# 使い方: pwsh -File miru.ps1 [-Port COM11]   q で Enter か Ctrl+C で終了
# 保存する値: Enter した瞬間の距離（今）と、その直前 10 回分（約 2 秒）
param([string]$Port = 'COM11')

$dir = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..\作戦\00_作戦比較\結果'))
$csv = Join-Path $dir ("前距離センサ_動的_{0:yyyy-MM-dd}.csv" -f (Get-Date))
if (-not (Test-Path $csv)) { 'ラベル,今,r1,r2,r3,r4,r5,r6,r7,r8,r9,r10' | Out-File $csv -Encoding utf8BOM }

$p = [System.IO.Ports.SerialPort]::new($Port, 115200)
$p.NewLine = "`n"
$p.Open()
Start-Sleep 2
$null = $p.ReadExisting()

Write-Host "保存先: $csv"
Write-Host 'ラベル（例: 4 / 30上6）を打って Enter で、その時の値を保存。q で Enter で終了'
Write-Host ''

$last = [System.Collections.Generic.Queue[double]]::new()
$d = $null
$label = ''
try {
  while ($true) {
    $changed = $false
    while ($p.BytesToRead -gt 0) {
      $line = $p.ReadLine().Trim()
      if ($line -eq '') { continue }
      $d = [double]$line
      $last.Enqueue($d)
      if ($last.Count -gt 10) { $null = $last.Dequeue() }
      $changed = $true
    }
    while ([Console]::KeyAvailable) {
      $k = [Console]::ReadKey($true)
      if ($k.Key -eq 'Enter') {
        if ($label -eq 'q') { return }
        if ($null -ne $d) {
          $v = @($last)
          $ok = $v | Where-Object { $_ -gt 0 } | Sort-Object
          $med = if ($ok) { $ok[[int][math]::Floor(($ok.Count - 1) / 2)] } else { '-' }
          "$label,$d,$($v -join ',')" | Out-File $csv -Append -Encoding utf8BOM
          Write-Host ("`e[2K`r保存 [{0}] 今 {1:0.0} cm / 直近2秒 だいたい {2} cm・0.0 は {3}/{4} 回" -f `
              $label, $d, $med, ($v.Count - $ok.Count), $v.Count) -ForegroundColor Green
        }
        $label = ''
      } elseif ($k.Key -eq 'Backspace') {
        if ($label.Length) { $label = $label.Substring(0, $label.Length - 1) }
      } elseif ($k.KeyChar -and -not [char]::IsControl($k.KeyChar)) {
        $label += $k.KeyChar
      }
      $changed = $true
    }
    if ($changed) {
      $txt = if ($null -eq $d) { '  ---' } elseif ($d -le 0) { '  0.0 cm 見えない' } else {
        '{0,5:0.0} cm {1}' -f $d, ('█' * [math]::Min(50, [int][math]::Round($d / 2)))
      }
      Write-Host ("`e[2K`r{0}   > {1}" -f $txt, $label) -NoNewline
    }
    Start-Sleep -Milliseconds 20
  }
} finally { $p.Close(); Write-Host '' }

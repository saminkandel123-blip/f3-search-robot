# test_sonar を書き込んだ Arduino と話す測定用ターミナル（シリアルモニタの代わり）
# 使い方: pwsh -File sokutei.ps1 [-Port COM11]
#   ラベル（例: 4 や 30左6）を入れて Enter → 10回測って表示し、CSV に1行追記する
#   q で終了
param([string]$Port = 'COM11')

$dir = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..\作戦\00_作戦比較\結果'))
$csv = Join-Path $dir ("前距離センサ_{0:yyyy-MM-dd}.csv" -f (Get-Date))
if (-not (Test-Path $csv)) { 'ラベル,r1,r2,r3,r4,r5,r6,r7,r8,r9,r10' | Out-File $csv -Encoding utf8BOM }

$p = [System.IO.Ports.SerialPort]::new($Port, 115200)
$p.NewLine = "`n"
$p.ReadTimeout = 3000
$p.Open()
Start-Sleep 2            # 開いた瞬間に UNO がリセットされるので起動を待つ
$null = $p.ReadExisting()

Write-Host "保存先: $csv"
Write-Host "ラベルを入れて Enter で10回測定（例: 4 / 30左6 / 60右10）。q で終了"
try {
  while ($true) {
    $label = Read-Host '>'
    if ($label -eq 'q') { break }
    $p.Write('m')        # 改行を付けると2回測ってしまうので m だけ送る
    $line = $p.ReadLine().Trim()
    $v = $line -split ',' | ForEach-Object { [double]$_ }
    $ok = $v | Where-Object { $_ -gt 0 } | Sort-Object
    $zero = $v.Count - $ok.Count
    $med = if ($ok) { $ok[[int][math]::Floor(($ok.Count - 1) / 2)] } else { '-' }
    Write-Host "  $line"
    Write-Host ("  だいたい {0} cm / 0.0 は {1}/10 回" -f $med, $zero) -ForegroundColor Cyan
    "$label,$line" | Out-File $csv -Append -Encoding utf8BOM
  }
} finally { $p.Close() }

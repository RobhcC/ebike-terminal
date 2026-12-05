param(
    [string]$Root = (Split-Path -Parent $PSScriptRoot)
)

# 生成 OLED 字库：ASCII 6x12 与界面用到的中文 12x12（宋体点阵）。
# 中文字形从 USER / APP / HARDWARE 下的字符串字面量中自动收集，
# 因此改动界面文字后重新运行本脚本即可，无需手工维护字表。
# 注意：调试串口输出（Debug_Printf 所在行）不参与收集，避免把不显示的字编进字库。

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
Add-Type -AssemblyName System.Windows.Forms

$scanDirs = @('USER', 'APP', 'HARDWARE')
$fontName = 'SimSun'
$fontSize = 12

$chars = New-Object 'System.Collections.Generic.HashSet[int]'

foreach ($d in $scanDirs) {
    $dir = Join-Path $Root $d
    if (-not (Test-Path $dir)) { continue }
    foreach ($f in (Get-ChildItem -Path $dir -Include *.c, *.h -Recurse -File)) {
        if ($f.Name -eq 'oled_font.c' -or $f.Name -eq 'oled_font.h') { continue }
        foreach ($line in (Get-Content $f.FullName -Encoding UTF8)) {
            if ($line -match 'Debug_Printf') { continue }
            foreach ($m in [regex]::Matches($line, '"((?:[^"\\\r\n]|\\.)*)"')) {
                foreach ($ch in $m.Groups[1].Value.ToCharArray()) {
                    if ([int]$ch -gt 127) { [void]$chars.Add([int]$ch) }
                }
            }
        }
    }
}

function Get-GlyphRows {
    param([int]$Code, [int]$W, [int]$H)

    $bmp = New-Object System.Drawing.Bitmap($W, $H)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.Clear([System.Drawing.Color]::Black)
    $font = New-Object System.Drawing.Font($fontName, $fontSize, [System.Drawing.FontStyle]::Regular, [System.Drawing.GraphicsUnit]::Pixel)
    $flags = [System.Windows.Forms.TextFormatFlags]::NoPadding -bor [System.Windows.Forms.TextFormatFlags]::NoPrefix
    [System.Windows.Forms.TextRenderer]::DrawText($g, [string][char]$Code, $font, (New-Object System.Drawing.Point(0, 0)), [System.Drawing.Color]::White, $flags)

    $rows = New-Object 'System.Collections.Generic.List[int]'
    for ($y = 0; $y -lt $H; $y++) {
        $v = 0
        for ($x = 0; $x -lt $W; $x++) {
            if ($bmp.GetPixel($x, $y).R -gt 127) { $v = $v -bor (1 -shl ($W - 1 - $x)) }
        }
        $rows.Add($v)
    }
    $g.Dispose(); $bmp.Dispose(); $font.Dispose()
    return $rows
}

function Show-Art {
    param([int[]]$Rows, [int]$W)
    foreach ($r in $Rows) {
        $s = ''
        for ($x = 0; $x -lt $W; $x++) {
            $s += $(if ($r -band (1 -shl ($W - 1 - $x))) { '#' } else { '.' })
        }
        Write-Output $s
    }
}

$warn = @()

# ---- ASCII 6x12 ----
$ascii = @{}
for ($c = 0x20; $c -le 0x7E; $c++) {
    $rows = Get-GlyphRows -Code $c -W 6 -H 12
    $ascii[$c] = $rows
    if ($c -ne 0x20 -and (($rows | Measure-Object -Sum).Sum -eq 0)) {
        $warn += ("ASCII 0x{0:X2} 渲染为空" -f $c)
    }
}

# ---- 中文 12x12 ----
$sorted = @($chars | Sort-Object)
$zh = @{}
foreach ($c in $sorted) {
    $rows = Get-GlyphRows -Code $c -W 12 -H 12
    $zh[$c] = $rows
    if ((($rows | Measure-Object -Sum).Sum -eq 0)) {
        $warn += ("中文 U+{0:X4} 渲染为空" -f $c)
    }
}

# ---- 生成 C 源码 ----
$sb = New-Object System.Text.StringBuilder
[void]$sb.AppendLine('/* 本文件由 tools/gen_font.ps1 自动生成，请勿手工修改 */')
[void]$sb.AppendLine('#include "oled_font.h"')
[void]$sb.AppendLine('')
[void]$sb.AppendLine('const uint8_t OLED_FontAscii6x12[95][12] = {')
for ($c = 0x20; $c -le 0x7E; $c++) {
    $hex = (($ascii[$c] | ForEach-Object { '0x{0:X2}' -f $_ }) -join ', ')
    [void]$sb.AppendLine(("    {{ {0} }},  /* 0x{1:X2} */" -f $hex, $c))
}
[void]$sb.AppendLine('};')
[void]$sb.AppendLine('')

if ($sorted.Count -gt 0) {
    $idx = (($sorted | ForEach-Object { '0x{0:X4}' -f $_ }) -join ', ')
    [void]$sb.AppendLine(("const uint16_t OLED_FontZhIndex[{0}] = {{ {1} }};" -f $sorted.Count, $idx))
    [void]$sb.AppendLine('')
    [void]$sb.AppendLine(("const uint16_t OLED_FontZh12x12[{0}][12] = {{" -f $sorted.Count))
    foreach ($c in $sorted) {
        $hex = (($zh[$c] | ForEach-Object { '0x{0:X4}' -f $_ }) -join ', ')
        [void]$sb.AppendLine(("    {{ {0} }},  /* U+{1:X4} */" -f $hex, $c))
    }
    [void]$sb.AppendLine('};')
} else {
    [void]$sb.AppendLine('const uint16_t OLED_FontZhIndex[1] = { 0 };')
    [void]$sb.AppendLine('const uint16_t OLED_FontZh12x12[1][12] = { { 0 } };')
}
[void]$sb.AppendLine('')
[void]$sb.AppendLine(("const uint8_t OLED_FontZhCount = {0};" -f $sorted.Count))

$hdr = @'
#ifndef __OLED_FONT_H
#define __OLED_FONT_H

#include <stdint.h>

/* 由 tools/gen_font.ps1 生成：ASCII 6x12 与界面用到的中文 12x12 点阵 */
extern const uint8_t  OLED_FontAscii6x12[95][12];
extern const uint16_t OLED_FontZhIndex[];      /* 码点升序 */
extern const uint16_t OLED_FontZh12x12[][12];  /* 每行 12 位，高位在左 */
extern const uint8_t  OLED_FontZhCount;

#endif
'@

# 源码与生成文件统一使用带 BOM 的 UTF-8：ARMCC 只有在文件带 BOM 时才能正确识别中文
$utf8 = New-Object System.Text.UTF8Encoding($true)
[System.IO.File]::WriteAllText((Join-Path $Root 'HARDWARE\oled_font.c'), $sb.ToString(), $utf8)
[System.IO.File]::WriteAllText((Join-Path $Root 'HARDWARE\oled_font.h'), ($hdr + "`r`n"), $utf8)

# ---- 报告 ----
Write-Output ("中文字形 {0} 个: {1}" -f $sorted.Count, (($sorted | ForEach-Object { [string][char]$_ }) -join ''))
foreach ($w in $warn) { Write-Output ("警告: {0}" -f $w) }

Write-Output '--- 抽样校验 A ---'
Show-Art -Rows $ascii[0x41] -W 6
Write-Output '--- 抽样校验 0 ---'
Show-Art -Rows $ascii[0x30] -W 6
if ($sorted.Count -gt 0) {
    Write-Output ("--- 抽样校验 U+{0:X4} ---" -f $sorted[0])
    Show-Art -Rows $zh[$sorted[0]] -W 12
}

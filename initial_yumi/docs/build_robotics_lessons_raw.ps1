$ErrorActionPreference = 'Stop'

$sessionPath = 'C:\Users\okafo\.codex\sessions\2026\08\04\rollout-2026-08-04T20-35-29-019fcf8f-b4c6-70f2-aad5-d01403ca2638.jsonl'
$docsPath = Split-Path -Parent $MyInvocation.MyCommand.Path

$messages = Get-Content -LiteralPath $sessionPath | ForEach-Object {
    try {
        $entry = $_ | ConvertFrom-Json
        if ($entry.type -eq 'response_item' -and
            $entry.payload.type -eq 'message' -and
            $entry.payload.role -eq 'assistant') {
            $entry.payload.content[0].text
        }
    }
    catch { }
}

$lessonOne = $messages | Where-Object { $_.StartsWith('The architecture has two layers:') } | Select-Object -First 1
$lessonTwo = $messages | Where-Object { $_.StartsWith('The short answer is: your system already contains equivalents') } | Select-Object -First 1

if (-not $lessonOne -or -not $lessonTwo) {
    throw 'Could not locate both original lesson messages in the session history.'
}

$rawNotes = $lessonOne + "`r`n`r`n---`r`n`r`n" + $lessonTwo
$rawPath = Join-Path $docsPath 'robotics_lessons.md'
[System.IO.File]::WriteAllText($rawPath, $rawNotes, [System.Text.UTF8Encoding]::new($false))

$encodedOne = [System.Net.WebUtility]::HtmlEncode($lessonOne)
$encodedTwo = [System.Net.WebUtility]::HtmlEncode($lessonTwo)
$html = @"
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Robotics Lessons — Original Notes</title>
<style>
@page { size: Letter; margin: 0.65in; }
* { box-sizing: border-box; }
body { margin: 0; background: #f3f6f8; color: #172033; font-family: "Segoe UI", Arial, sans-serif; }
.cover { min-height: 9in; display: flex; flex-direction: column; justify-content: center; padding: 0.65in; background: linear-gradient(145deg, #102f4c, #1b6370); color: white; page-break-after: always; }
.cover .label { color: #92d8d2; letter-spacing: 0.16em; text-transform: uppercase; font-weight: 700; }
.cover h1 { margin: 18px 0; font-size: 34pt; line-height: 1.1; }
.cover p { max-width: 620px; font-size: 15pt; line-height: 1.5; color: #d9edf0; }
.lesson { width: 100%; background: white; padding: 0; page-break-before: always; }
.lesson-title { padding: 18px 22px; color: white; background: #17496f; border-left: 9px solid #e58e45; font-size: 16pt; font-weight: 700; }
pre.notes { margin: 0; padding: 24px 28px; white-space: pre-wrap; overflow-wrap: anywhere; font: 9.15pt/1.52 Consolas, "Cascadia Mono", monospace; tab-size: 4; }
</style>
</head>
<body>
<section class="cover">
  <div class="label">Original, unabridged notes</div>
  <h1>Robotics Lessons</h1>
  <p>Autonomous ABB YuMi pick-and-place architecture and its relationship to Isaac Sim Action Graphs, controllers, articulations, joint drives, and PhysX.</p>
</section>
<section class="lesson">
  <div class="lesson-title">Lesson One — Autonomous Pick-and-Place Architecture</div>
  <pre class="notes">$encodedOne</pre>
</section>
<section class="lesson">
  <div class="lesson-title">Lesson Two — Isaac Sim Robotics Concepts</div>
  <pre class="notes">$encodedTwo</pre>
</section>
</body>
</html>
"@

$htmlPath = Join-Path $docsPath 'robotics_lessons.html'
[System.IO.File]::WriteAllText($htmlPath, $html, [System.Text.UTF8Encoding]::new($false))

[pscustomobject]@{
    RawNotes = $rawPath
    Html = $htmlPath
    LessonOneCharacters = $lessonOne.Length
    LessonTwoCharacters = $lessonTwo.Length
}

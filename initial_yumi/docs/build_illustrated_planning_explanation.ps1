$ErrorActionPreference = 'Stop'

$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$source = Join-Path $root 'YuMi_Planning_Explanation.docx'
$outDocx = Join-Path $root 'YuMi_Planning_Explanation_illustrated.docx'
$outPdf = Join-Path $root 'YuMi_Planning_Explanation_illustrated.pdf'
$figDir = Join-Path $root 'images\task-space target images\publication'

$figures = @(
    @('01_approach_target_labeled.png', 'Figure 3.1. Approach target: calibrated horizontal grasp correction and vertical clearance h.'),
    @('02_pickup_contact_target_labeled.png', 'Figure 3.2. Pickup contact target: the TCP descends to the corrected cube-center position.'),
    @('03_lift_target_labeled.png', 'Figure 3.3. Lift target: after grasp closure, the TCP rises vertically by h.'),
    @('04_above_placement_target_labeled.png', 'Figure 3.4. Above-placement target: transport ends at a clearance height h above the calibrated release point.'),
    @('05_placement_contact_target_labeled.png', 'Figure 3.5. Placement contact target: the TCP lowers by h to the corrected release position.')
)

$workingSource = Join-Path $env:TEMP 'YuMi_Planning_Explanation_working.docx'
Copy-Item -LiteralPath $source -Destination $workingSource -Force

$word = New-Object -ComObject Word.Application
$word.Visible = $false
$word.DisplayAlerts = 0
$word.AutomationSecurity = 3
try {
    $doc = $word.Documents.Open($workingSource, $false, $false)
    $doc.SaveAs2($outDocx, 16)

    $findRange = $doc.Content.Duplicate
    $findRange.Find.ClearFormatting()
    $findRange.Find.Text = 'Note: Important distinction: these are Cartesian or task-space targets.'
    if (-not $findRange.Find.Execute()) {
        throw 'Could not locate the Section 3 insertion point.'
    }

    $insert = $doc.Range($findRange.Start, $findRange.Start)
    $insert.InsertBefore("Visual guide to the five task-space targets`r")
    $insert.SetRange($findRange.Start, $findRange.Start + 44)
    $insert.Style = $doc.Styles.Item('Heading 2')
    $insert.Collapse(0)
    $insert.InsertAfter("The crosshair marks the commanded tool-center-point (TCP). The plan inset separates the calibrated horizontal corrections (delta x and delta y), while the elevation inset shows the clearance h added only along z.`r")
    $insert.Collapse(0)

    foreach ($item in $figures) {
        $path = Join-Path $figDir $item[0]
        if (-not (Test-Path -LiteralPath $path)) { throw "Missing figure: $path" }
        $shape = $doc.InlineShapes.AddPicture($path, $false, $true, $insert)
        $shape.LockAspectRatio = -1
        $shape.Width = $word.InchesToPoints(6.45)
        $insert.SetRange($shape.Range.End, $shape.Range.End)
        $insert.InsertAfter("`r$item[1]`r")
        $captionStart = $shape.Range.End + 1
        $captionEnd = $captionStart + $item[1].Length
        $caption = $doc.Range($captionStart, $captionEnd)
        $caption.Style = $doc.Styles.Item('Caption')
        $caption.ParagraphFormat.Alignment = 1
        $insert.SetRange($captionEnd + 1, $captionEnd + 1)
    }

    $doc.Save()
    $doc.ExportAsFixedFormat($outPdf, 17)
    $doc.Close($false)
}
finally {
    $word.Quit()
    [Runtime.InteropServices.Marshal]::ReleaseComObject($word) | Out-Null
    Remove-Item -LiteralPath $workingSource -Force -ErrorAction SilentlyContinue
}

Get-Item -LiteralPath $outDocx, $outPdf | Select-Object FullName, Length, LastWriteTime

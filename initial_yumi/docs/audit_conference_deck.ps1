$ErrorActionPreference = "Stop"
$pptx = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\Ideal_Robotic_System_Conference_Deck.pptx"
$powerPoint = New-Object -ComObject PowerPoint.Application
$presentation = $powerPoint.Presentations.Open($pptx, $true, $false, $false)
$issues = @()
$slideWidth = $presentation.PageSetup.SlideWidth
$slideHeight = $presentation.PageSetup.SlideHeight
foreach($slide in $presentation.Slides){
    foreach($shape in $slide.Shapes){
        if($shape.Left -lt -0.5 -or $shape.Top -lt -0.5 -or ($shape.Left + $shape.Width) -gt ($slideWidth + 0.5) -or ($shape.Top + $shape.Height) -gt ($slideHeight + 0.5)){
            $issues += "Slide $($slide.SlideIndex): shape outside canvas: $($shape.Name)"
        }
        if($shape.HasTextFrame -eq -1 -and $shape.TextFrame.HasText -eq -1){
            $boundHeight = $shape.TextFrame2.TextRange.BoundHeight
            $boundWidth = $shape.TextFrame2.TextRange.BoundWidth
            if($boundHeight -gt ($shape.Height + 1) -or $boundWidth -gt ($shape.Width + 1)){
                $issues += "Slide $($slide.SlideIndex): text overflow: $($shape.Name) ($([math]::Round($boundWidth,1))x$([math]::Round($boundHeight,1)) in $([math]::Round($shape.Width,1))x$([math]::Round($shape.Height,1)))"
            }
        }
    }
}
$slideCount = $presentation.Slides.Count
$presentation.Close()
$powerPoint.Quit()
[System.Runtime.InteropServices.Marshal]::ReleaseComObject($presentation) | Out-Null
[System.Runtime.InteropServices.Marshal]::ReleaseComObject($powerPoint) | Out-Null
if($issues.Count -gt 0){$issues; exit 1}
"PASS: no text overflow or off-canvas shapes across $slideCount slides"

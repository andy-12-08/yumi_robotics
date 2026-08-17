$ErrorActionPreference = "Stop"
$pptx = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\Ideal_Robotic_System_Conference_Deck.pptx"
$preview = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\conference_deck_preview"
$powerPoint = New-Object -ComObject PowerPoint.Application
$powerPoint.Visible = -1
$presentation = $powerPoint.Presentations.Open($pptx, $true, $false, $false)
$presentation.Export($preview, "PNG", 1600, 900)
$presentation.Close()
$powerPoint.Quit()
[System.Runtime.InteropServices.Marshal]::ReleaseComObject($presentation) | Out-Null
[System.Runtime.InteropServices.Marshal]::ReleaseComObject($powerPoint) | Out-Null
Get-ChildItem -LiteralPath $preview | Select-Object Name, Length

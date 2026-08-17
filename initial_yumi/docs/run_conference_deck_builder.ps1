$ErrorActionPreference = "Stop"
$builder = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\build_conference_deck.ps1"
$source = [System.IO.File]::ReadAllText($builder, [System.Text.Encoding]::UTF8)
$script = [ScriptBlock]::Create($source)
& $script

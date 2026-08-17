param(
  [string]$OutputPath = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\Ideal_Robotic_System_Conference_Deck.pptx",
  [string]$PdfPath = "C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\Ideal_Robotic_System_Conference_Deck.pdf"
)
$ErrorActionPreference = "Stop"
$ppt = New-Object -ComObject PowerPoint.Application
$ppt.Visible = -1
$deck = $ppt.Presentations.Add()
$deck.PageSetup.SlideWidth = 960; $deck.PageSetup.SlideHeight = 540
function RGB([int]$r,[int]$g,[int]$b){$r+256*$g+65536*$b}
$INK=RGB 13 35 62; $SLATE=RGB 72 95 119; $PALE=RGB 242 247 249; $LINE=RGB 211 222 229
$WHITE=RGB 255 255 255; $TEAL=RGB 0 158 166; $BLUE=RGB 26 118 190; $GOLD=RGB 245 171 36
$GREEN=RGB 24 151 112; $RED=RGB 204 65 73; $PURPLE=RGB 103 82 187
$assetDir="C:\Users\okafo\OneDrive\Documents\projects\robotics\isaac_sim\yumi\initial_yumi\docs\conference_assets"
$approach=Join-Path $assetDir "physics_01_approach.png"; $grasp=Join-Path $assetDir "physics_02_grasp.png"
$lift=Join-Path $assetDir "physics_03_lift.png"; $transport=Join-Path $assetDir "physics_04_transport.png"
$place=Join-Path $assetDir "physics_05_place.png"; $release=Join-Path $assetDir "physics_06_release.png"
function Slide([int]$bg=$WHITE){Start-Sleep -Milliseconds 40;$s=$deck.Slides.Add($deck.Slides.Count+1,12);$s.FollowMasterBackground=$false;$s.Background.Fill.ForeColor.RGB=$bg;$s}
function Text($s,[string]$t,[float]$x,[float]$y,[float]$w,[float]$h,[float]$z=18,[int]$c=$INK,[bool]$b=$false,[int]$a=1,[string]$font="Aptos"){
  $q=$s.Shapes.AddTextbox(1,$x,$y,$w,$h);$q.TextFrame.MarginLeft=0;$q.TextFrame.MarginRight=0;$q.TextFrame.MarginTop=0;$q.TextFrame.MarginBottom=0
  $q.TextFrame.WordWrap=$true;$q.TextFrame.TextRange.Text=$t;$q.TextFrame.TextRange.Font.Name=$font;$q.TextFrame.TextRange.Font.Size=$z
  $q.TextFrame.TextRange.Font.Color.RGB=$c;$q.TextFrame.TextRange.Font.Bold=[int]$b;$q.TextFrame.TextRange.ParagraphFormat.Alignment=$a;$q.TextFrame2.AutoSize=2;$q
}
function Box($s,[float]$x,[float]$y,[float]$w,[float]$h,[int]$fill=$PALE,[int]$stroke=$LINE,[float]$radius=0){
  $q=$s.Shapes.AddShape($(if($radius){5}else{1}),$x,$y,$w,$h);$q.Fill.ForeColor.RGB=$fill;$q.Line.ForeColor.RGB=$stroke
  if($fill -eq $stroke){$q.Line.Transparency=1};$q
}
function Rule($s,[float]$x1,[float]$y1,[float]$x2,[float]$y2,[int]$c=$LINE,[float]$weight=1,[bool]$arrow=$false){
  $q=$s.Shapes.AddLine($x1,$y1,$x2,$y2);$q.Line.ForeColor.RGB=$c;$q.Line.Weight=$weight;if($arrow){$q.Line.EndArrowheadStyle=3};$q
}
function Pic($s,[string]$p,[float]$x,[float]$y,[float]$w,[float]$h){$s.Shapes.AddPicture($p,$false,$true,$x,$y,$w,$h)}
function Header($s,[string]$section,[string]$title,[string]$sub=""){
  Text $s $section 48 25 300 18 10 $TEAL $true | Out-Null; Text $s $title 48 53 864 49 29 $INK $true | Out-Null
  if($sub){Text $s $sub 48 109 850 34 14 $SLATE $false | Out-Null}
}
function Footer($s,[string]$label){Rule $s 48 508 912 508 $LINE 1|Out-Null;Text $s $label 48 516 400 14 8 $SLATE $true|Out-Null;Text $s ([string]$s.SlideIndex) 882 515 30 14 8 $TEAL $true 3|Out-Null}
function Tag($s,[string]$t,[float]$x,[float]$y,[float]$w,[int]$fill=$TEAL,[int]$color=$WHITE){Box $s $x $y $w 25 $fill $fill 1|Out-Null;Text $s $t ($x+7) ($y+5) ($w-14) 15 9 $color $true 2|Out-Null}
function Notes($s,[string]$t){try{$s.NotesPage.Shapes.Placeholders.Item(2).TextFrame.TextRange.Text=$t}catch{}}

# 1 - Cover
$s=Slide
Text $s "ABB YuMi / NVIDIA ISAAC SIM" 80 65 800 20 11 $TEAL $true 2|Out-Null
Text $s "From a moving model`nto an autonomous robot" 105 130 750 112 37 $INK $true 2|Out-Null
Box $s 405 270 150 6 $GOLD $GOLD|Out-Null
Text $s "A physically grounded pick-and-place system`nbuilt through five engineering stages" 180 305 600 62 18 $SLATE $false 2|Out-Null
Tag $s "ROBOTICS CONFERENCE" 402 401 156 $INK $WHITE
Text $s "Geometry  /  Contact  /  Motion  /  Autonomy  /  Evidence" 230 465 500 18 10 $SLATE $true 2|Out-Null
Notes $s "This is the story of how a YuMi model evolved into a camera-driven manipulation system. The emphasis is not one algorithm. It is the sequence of engineering decisions that made the final result physically meaningful, observable, testable, and repeatable."

# Talk map
$s=Slide;Header $s "35-MINUTE TALK MAP" "One system, told in three acts" "The narrative moves from credibility, through integration, to evidence and future learning."
$acts=@(@("ACT I","MAKE IT PHYSICAL","geometry  /  contact  /  motion","What must be true before autonomy?",$BLUE),@("ACT II","CLOSE THE LOOP","perception  /  planning  /  supervision","How does the robot act from evidence?",$TEAL),@("ACT III","EARN TRUST","qualification  /  limits  /  AI","What has been proven, and what comes next?",$GREEN))
for($i=0;$i-lt 3;$i++){$x=48+$i*294;Box $s $x 185 266 242 $WHITE $LINE 1|Out-Null;Box $s $x 185 266 8 $acts[$i][4] $acts[$i][4]|Out-Null;Text $s $acts[$i][0] ($x+22) 215 220 18 10 $acts[$i][4] $true|Out-Null;Text $s $acts[$i][1] ($x+22) 250 220 25 16 $INK $true|Out-Null;Text $s $acts[$i][2] ($x+22) 294 220 42 12 $SLATE|Out-Null;Rule $s ($x+22) 349 ($x+244) 349 $LINE 1|Out-Null;Text $s $acts[$i][3] ($x+22) 369 220 42 12 $INK $true|Out-Null}
Footer $s "TALK MAP";Notes $s "The talk has three acts. First, we establish physical credibility. Second, we close the autonomy loop. Third, we show evidence, state the deployment boundary, and explain how this baseline becomes an expert for learning."

# 2 - Hook
$s=Slide; Header $s "THE QUESTION" "When is a simulation actually robotics?" "A convincing animation can still violate sensing, contact, or control."
Box $s 48 182 394 238 $PALE $LINE 1|Out-Null; Text $s "LOOKS RIGHT" 78 211 330 18 11 $RED $true 2|Out-Null
Text $s "Move the arm`nMove the cube`nDeclare success" 78 257 330 102 25 $INK $true 2|Out-Null
Box $s 518 182 394 238 $PALE $TEAL 1|Out-Null; Text $s "IS PHYSICALLY RIGHT" 548 211 334 18 11 $GREEN $true 2|Out-Null
Text $s "Sense`nCommand`nContact`nVerify" 548 248 334 128 23 $INK $true 2|Out-Null
Text $s "Our rule: the cube moves only because contact forces support it." 195 449 570 25 15 $TEAL $true 2|Out-Null; Footer $s "THE ENGINEERING TEST"
Notes $s "A simulated pick-and-place is easy to fake accidentally. The object can be teleported, parented to the hand, or targeted from privileged simulator state. We adopted a stricter rule: the object must move only because the gripper commands create contact forces that PhysX can sustain."

# Acceptance definition
$s=Slide;Header $s "THE DEFINITION OF DONE" "Five conditions for a credible autonomous pick-and-place" "Success is a chain of evidence; breaking any link invalidates the run."
$criteria=@(@("1","OBSERVE","Target comes from rendered RGB-D",$BLUE),@("2","PLAN","Robot poses are solved, not memorized",$TEAL),@("3","EXECUTE","Joint drives command the articulation",$PURPLE),@("4","GRASP","PhysX contact alone carries the cube",$GOLD),@("5","VERIFY","Lift and placement are measured",$GREEN))
for($i=0;$i-lt 5;$i++){$y=173+$i*59;Text $s $criteria[$i][0] 70 $y 34 25 17 $criteria[$i][3] $true 2|Out-Null;Text $s $criteria[$i][1] 122 ($y+2) 125 20 12 $INK $true|Out-Null;Rule $s 255 ($y+12) 315 ($y+12) $criteria[$i][3] 3 $true|Out-Null;Text $s $criteria[$i][2] 338 ($y-1) 520 28 15 $INK|Out-Null;if($i-lt 4){Rule $s 70 ($y+42) 875 ($y+42) $LINE 1|Out-Null}}
Tag $s "ALL FIVE MUST PASS" 338 468 520 $INK $WHITE;Footer $s "ACCEPTANCE CONTRACT";Notes $s "This is our operational definition of autonomy. The system must observe through rendered sensors, solve motion from that observation, command the robot through drives, carry by contact alone, and verify the outcome. A run that skips any one of these is not accepted."

# 3 - Evolution
$s=Slide; Header $s "THE BUILD" "Five stages, one uncertainty at a time" "Each stage had to earn the right to introduce the next problem."
$names=@("1  GEOMETRY","2  GRASP","3  MOTION","4  TASK","5  AUTONOMY");$details=@("USD, joints, colliders","contact, friction, drives","smooth trajectories","state-machine execution","RGB-D, IK, recovery")
$colors=@($BLUE,$GOLD,$PURPLE,$TEAL,$GREEN)
for($i=0;$i -lt 5;$i++){$x=48+$i*174;Box $s $x 194 150 188 $WHITE $LINE 1|Out-Null;Box $s $x 194 150 8 $colors[$i] $colors[$i]|Out-Null;Text $s $names[$i] ($x+14) 224 122 36 13 $colors[$i] $true|Out-Null;Text $s $details[$i] ($x+14) 284 122 62 14 $INK $false|Out-Null;if($i-lt 4){Rule $s ($x+150) 288 ($x+174) 288 $LINE 2 $true|Out-Null}}
Text $s "DECOMPOSE  /  TEST  /  INTEGRATE  /  QUALIFY" 190 435 580 24 16 $INK $true 2|Out-Null; Footer $s "SYSTEM EVOLUTION"
Notes $s "The decomposition is the method. Stage 1 established trustworthy geometry. Stage 2 established a physical hold. Stage 3 tested that hold during motion. Stage 4 integrated the task. Stage 5 removed privileged targeting and introduced perception, planning, supervision, and qualification."

# 4 - Stage 1
$s=Slide; Header $s "STAGE 1 / REPRESENTATION" "The robot must be trustworthy before it is intelligent" "A render mesh is not a collision model. A scene file is part of the control system."
Box $s 48 182 390 250 $INK $INK 1|Out-Null;Text $s "/World/YuMi" 78 211 330 28 19 $WHITE $true 2|Out-Null
$items=@("stable prim hierarchy","valid joints and limits","finger and ground colliders","replayable USD stage")
for($i=0;$i-lt 4;$i++){Text $s "0$($i+1)" 78 (266+$i*35) 35 18 10 $TEAL $true|Out-Null;Text $s $items[$i] 120 (263+$i*35) 260 22 14 $WHITE|Out-Null}
Box $s 486 182 426 250 $PALE $LINE 1|Out-Null;Text $s "Engineering lesson" 516 214 360 24 13 $GOLD $true|Out-Null
Text $s "The world model defines what the solver and controller believe exists." 516 267 350 100 25 $INK $true|Out-Null
Footer $s "GEOMETRY AND COLLISION";Notes $s "Stage 1 fixed representation: stable paths, valid joints, collision geometry, ground contact, and replayability. This work is foundational because every downstream component depends on the scene graph."

# Scene graph anatomy
$s=Slide;Header $s "STAGE 1 / SCENE ANATOMY" "One robot, three representations" "Visual appearance, collision geometry, and articulation state serve different consumers."
$layers=@(@("VISUAL MESH","What the camera renders","materials  /  textures  /  appearance",$BLUE),@("COLLISION MESH","What PhysX can contact","finger pads  /  links  /  ground",$GOLD),@("ARTICULATION","What the controller commands","joints  /  limits  /  drive targets",$PURPLE))
for($i=0;$i-lt 3;$i++){$y=182+$i*91;Box $s 75 $y 810 70 $WHITE $layers[$i][3] 1|Out-Null;Box $s 75 $y 12 70 $layers[$i][3] $layers[$i][3]|Out-Null;Text $s $layers[$i][0] 110 ($y+14) 185 20 12 $layers[$i][3] $true|Out-Null;Text $s $layers[$i][1] 315 ($y+12) 245 22 14 $INK $true|Out-Null;Text $s $layers[$i][2] 590 ($y+14) 260 34 11 $SLATE|Out-Null}
Text $s "Visible collision overlays caused the earlier gripper-color artifact; physics remained valid after restoring the original visual meshes." 120 467 720 32 12 $RED $true 2|Out-Null;Footer $s "SCENE REPRESENTATION";Notes $s "This distinction also explains the gripper visualization issue encountered during documentation. Collision meshes had become visible over the render meshes. Restoring the visual representation did not disable collision physics; it only returned each representation to its proper consumer."

# 5 - Stage 2
$s=Slide; Header $s "STAGE 2 / CONTACT" "A closed gripper is not evidence of a grasp" "The test is whether the object remains supported when gravity and motion act on it."
Pic $s $grasp 48 174 540 304|Out-Null;Box $s 62 188 165 27 $WHITE $WHITE 1|Out-Null;Text $s "REAL PHYSICS-RUN FRAME" 70 195 149 14 8 $INK $true 2|Out-Null
Text $s "40 g" 638 182 240 52 34 $TEAL $true|Out-Null;Text $s "cube mass" 640 228 230 20 12 $SLATE|Out-Null
Rule $s 638 265 875 265 $LINE 1|Out-Null;Text $s "0.5 mm" 638 282 240 43 27 $INK $true|Out-Null;Text $s "contact offset" 640 323 230 20 12 $SLATE|Out-Null
Rule $s 638 360 875 360 $LINE 1|Out-Null;Text $s "NO" 638 379 95 42 27 $RED $true|Out-Null;Text $s "attachment or`nkinematic carry" 716 380 160 46 13 $INK $true|Out-Null
Footer $s "GRASP PHYSICS";Notes $s "The early grasp could look stable for the wrong reasons. The final model uses explicit mass, inertia, bounded friction, small contact offsets, and symmetric finger commands. Nothing is attached to the gripper; PhysX determines whether the cube holds, slips, ejects, or drops."

# Grasp mechanics
$s=Slide;Header $s "WHY THE GRASP HOLDS" "Commands do not grip the cube; contact forces do" "The controller closes the fingers. PhysX resolves the physical consequence."
Box $s 320 215 110 170 $BLUE $BLUE 1|Out-Null;Box $s 530 215 110 170 $BLUE $BLUE 1|Out-Null;Box $s 450 260 60 80 $TEAL $TEAL 1|Out-Null
Rule $s 430 300 449 300 $GOLD 5 $true|Out-Null;Rule $s 530 300 511 300 $GOLD 5 $true|Out-Null;Rule $s 480 340 480 410 $RED 4 $true|Out-Null
Text $s "normal force" 287 407 145 18 11 $GOLD $true 2|Out-Null;Text $s "normal force" 528 407 145 18 11 $GOLD $true 2|Out-Null;Text $s "gravity" 450 430 60 18 11 $RED $true 2|Out-Null
Text $s "HOLD" 72 207 170 24 16 $GREEN $true|Out-Null;Text $s "friction capacity`nexceeds gravity + motion" 72 248 190 62 14 $INK|Out-Null
Text $s "FAIL" 710 207 170 24 16 $RED $true|Out-Null;Text $s "insufficient force, slip,`nimpact, or unstable contact" 710 248 185 62 14 $INK|Out-Null
Tag $s "POLICY OR PLANNER -> COMMANDS -> ACTUATOR MODEL -> PHYSX CONTACT" 180 470 600 $INK $WHITE;Footer $s "CONTACT MECHANICS";Notes $s "The policy or planner does not calculate a magical grasp. It asks the gripper to close. The actuator model produces finger forces, and PhysX solves contact, friction, gravity, and inertia. The cube remains supported only when the available frictional force exceeds gravitational and motion-induced loads."

# Stage 4 controller
$s=Slide;Header $s "STAGE 4 / TASK LOGIC" "A state machine turns capabilities into a task" "Each phase has an entry condition, command, completion test, and timeout."
$ph=@("OBSERVE","APPROACH","DESCEND","CLOSE","LIFT","TRANSPORT","LOWER","RELEASE","RETREAT")
for($i=0;$i-lt 9;$i++){$row=[math]::Floor($i/5);$col=$i%5;$x=45+$col*181;$y=190+$row*115;Box $s $x $y 145 68 $WHITE $(if($i-in@(0,3,4,7)){$TEAL}else{$LINE}) 1|Out-Null;Text $s ([string]($i+1)) ($x+9) ($y+8) 24 16 9 $GOLD $true|Out-Null;Text $s $ph[$i] ($x+8) ($y+31) 129 20 10 $INK $true 2|Out-Null;if($i-lt 8){if($i-ne 4){Rule $s ($x+145) ($y+34) ($x+177) ($y+34) $LINE 2 $true|Out-Null}else{Rule $s 855 258 855 305 $LINE 2 $true|Out-Null}}}
Box $s 407 420 505 47 $PALE $PALE 1|Out-Null;Text $s "Failure at any phase -> safe fault or bounded re-observation" 430 434 460 20 12 $RED $true 2|Out-Null;Footer $s "TASK CONTROLLER";Notes $s "A deterministic state machine provides explainability. Every phase has a command and an observable completion condition. Timeouts prevent indefinite waiting. Later, perception and recovery were added around this structure rather than replacing it."

# Physical sequence
$s=Slide; Header $s "STAGES 3-4 / INTEGRATION" "The grasp must survive the entire trajectory" "Six verified frames from one successful autonomous physics run."
$pics=@($approach,$grasp,$lift,$transport,$place,$release);$labs=@("APPROACH","GRASP","LIFT","TRANSPORT","PLACE","RELEASE")
for($i=0;$i-lt 6;$i++){$row=[math]::Floor($i/3);$col=$i%3;$x=48+$col*294;$y=172+$row*158;Pic $s $pics[$i] $x $y 276 155|Out-Null;Box $s $x ($y+126) 276 29 $INK $INK|Out-Null;Text $s $labs[$i] ($x+8) ($y+134) 260 14 9 $WHITE $true 2|Out-Null}
Footer $s "PHYSICAL TASK SEQUENCE";Notes $s "These are not posed or fabricated frames. They were captured from one completed controller run and gated by live physical criteria at approach, grasp, lift, transport, placement, and release."

# Automation to autonomy
$s=Slide;Header $s "THE TURNING POINT" "A complete task was still not autonomous" "Stage 4 could execute; Stage 5 had to estimate, adapt, and verify."
Text $s "HIDDEN ASSUMPTION" 74 178 290 18 11 $RED $true|Out-Null;Text $s "EXPLICIT COMPONENT" 560 178 290 18 11 $GREEN $true|Out-Null
$changes=@(@("Known cube position","Rendered RGB-D estimator"),@("Fixed arm poses","6D inverse kinematics"),@("Path assumed clear","Collision and dynamics preflight"),@("One-shot execution","Supervisor and bounded recovery"),@("Success judged visually","Measured lift and placement"))
for($i=0;$i-lt 5;$i++){$y=215+$i*54;Box $s 65 $y 330 38 $PALE $PALE 1|Out-Null;Text $s $changes[$i][0] 82 ($y+9) 295 19 13 $INK|Out-Null;Rule $s 410 ($y+19) 535 ($y+19) $TEAL 3 $true|Out-Null;Box $s 550 $y 345 38 $WHITE $TEAL 1|Out-Null;Text $s $changes[$i][1] 568 ($y+9) 310 19 13 $INK $true|Out-Null}
Footer $s "FROM AUTOMATION TO AUTONOMY";Notes $s "This is the systems-engineering transition. Every hidden assumption became an explicit component with an interface and failure mode. That is what changed the project from a scripted automation demonstration into a bounded autonomous system."

# 7 - Autonomy loop
$s=Slide; Header $s "STAGE 5 / AUTONOMY" "Close the loop from pixels to outcome" "Autonomy appeared when hidden assumptions became explicit components."
$nodes=@(@("RGB-D","pixels + depth",80,205,$BLUE),@("ESTIMATE","target pose",245,205,$TEAL),@("PLAN","6D IK",410,205,$GREEN),@("PREFLIGHT","safe path",575,205,$GOLD),@("CONTROL","joint drives",740,205,$PURPLE),@("PHYSX","contact",575,350,$PURPLE),@("VERIFY","outcome",410,350,$GREEN),@("SUPERVISE","retry / fault",245,350,$RED))
foreach($n in $nodes){Box $s $n[2] $n[3] 135 72 $WHITE $n[4] 1|Out-Null;Text $s $n[0] ($n[2]+8) ($n[3]+14) 119 18 11 $n[4] $true 2|Out-Null;Text $s $n[1] ($n[2]+8) ($n[3]+40) 119 17 10 $INK $false 2|Out-Null}
for($i=0;$i-lt 4;$i++){Rule $s (215+$i*165) 241 (240+$i*165) 241 $LINE 2 $true|Out-Null};Rule $s 807 277 642 349 $LINE 2 $true|Out-Null;Rule $s 575 386 545 386 $LINE 2 $true|Out-Null;Rule $s 410 386 380 386 $LINE 2 $true|Out-Null;Rule $s 245 386 145 386 $RED 2 $true|Out-Null;Rule $s 145 386 145 279 $RED 2 $true|Out-Null
Footer $s "CLOSED-LOOP ARCHITECTURE";Notes $s "Walk clockwise. Rendered RGB-D produces the observation. Target estimation and calibration provide a robot-frame pose. IK and preflight produce an executable plan. Joint drives act through PhysX. Verification and supervision close the loop."

# 8 - Perception
$s=Slide; Header $s "PERCEPTION" "The planner sees camera data, not simulator truth" "Every observation carries source, confidence, timestamp, and workspace validity."
Pic $s $approach 48 175 465 262|Out-Null
$steps=@(@("01","SEGMENT","chromatic target"),@("02","FILTER","nearest depth cluster"),@("03","PROJECT","pixels to 3D"),@("04","GATE","confidence + freshness"))
for($i=0;$i-lt 4;$i++){$y=177+$i*66;Text $s $steps[$i][0] 558 $y 35 20 10 $TEAL $true|Out-Null;Text $s $steps[$i][1] 604 $y 130 20 12 $INK $true|Out-Null;Text $s $steps[$i][2] 735 $y 175 20 11 $SLATE|Out-Null;if($i-lt 3){Rule $s 558 ($y+42) 910 ($y+42) $LINE 1|Out-Null}}
Tag $s "LOW CONFIDENCE = NO MOTION" 558 443 352 $RED $WHITE;Footer $s "RENDERED RGB-D"
Notes $s "The detector uses rendered color and depth, then back-projects the selected depth cluster into 3D. Provenance is explicit. A low-confidence or stale observation fails closed before motion. Ground truth is used only for simulation scoring, not target acquisition."

# Coordinate frames
$s=Slide;Header $s "CALIBRATION" "A camera point is not yet a robot target" "The estimate must pass through a documented chain of coordinate transforms."
$frames=@(@("IMAGE","u, v, depth",$BLUE),@("CAMERA","x, y, z",$TEAL),@("WORLD","simulation frame",$GOLD),@("YUMI BASE","planner frame",$GREEN))
for($i=0;$i-lt 4;$i++){$x=55+$i*225;Box $s $x 215 170 105 $WHITE $frames[$i][2] 1|Out-Null;Text $s $frames[$i][0] ($x+10) 238 150 20 12 $frames[$i][2] $true 2|Out-Null;Text $s $frames[$i][1] ($x+10) 276 150 20 11 $INK $false 2|Out-Null;if($i-lt 3){Rule $s ($x+170) 267 ($x+220) 267 $LINE 3 $true|Out-Null}}
Text $s "intrinsics" 214 190 75 16 9 $SLATE $true 2|Out-Null;Text $s "camera pose" 427 190 95 16 9 $SLATE $true 2|Out-Null;Text $s "base transform" 645 190 110 16 9 $SLATE $true 2|Out-Null
Box $s 145 375 670 72 $PALE $PALE 1|Out-Null;Text $s "Simulation baseline" 170 392 160 18 11 $GREEN $true|Out-Null;Text $s "known, repeatable frame relationship" 340 392 430 18 12 $INK|Out-Null;Text $s "Physical deployment" 170 418 160 18 11 $RED $true|Out-Null;Text $s "requires measured hand-eye calibration" 340 418 430 18 12 $INK|Out-Null
Footer $s "COORDINATE TRANSFORMS";Notes $s "Depth back-projection yields a point in the camera frame, not a robot command. The software transforms that point through camera, world, and YuMi-base frames. In simulation these transforms are known and repeatable. A physical cell requires measured hand-eye calibration and validation."

# 9 - Safety stack
$s=Slide; Header $s "PLANNING AND ENFORCEMENT" "Reachable is not the same as executable" "The controller must pass three independent gates before and during motion."
$cols=@(@("1","IK","pose error`ndamping`njoint limits",$GREEN),@("2","PREFLIGHT","workspace`nlink collision`nvelocity / jerk",$GOLD),@("3","RUNTIME","command bounds`ntimeouts`nfault records",$TEAL))
for($i=0;$i-lt 3;$i++){$x=48+$i*294;Box $s $x 187 266 242 $PALE $LINE 1|Out-Null;Text $s $cols[$i][0] ($x+20) 207 40 34 24 $cols[$i][3] $true|Out-Null;Text $s $cols[$i][1] ($x+70) 211 160 24 14 $INK $true|Out-Null;Rule $s ($x+20) 254 ($x+246) 254 $cols[$i][3] 3|Out-Null;Text $s $cols[$i][2] ($x+24) 284 215 105 18 $INK|Out-Null}
Text $s "Simulation safety contract - not a safety-rated physical cell" 228 460 504 22 13 $RED $true 2|Out-Null;Footer $s "DEFENSE IN DEPTH"
Notes $s "IK convergence alone does not authorize motion. The plan must satisfy workspace, table, full-link collision, self-collision, velocity, acceleration, and jerk checks. Runtime guards enforce bounds and structured failure. This is the right software contract, but it is not safety certification."

# Supervisor
$s=Slide;Header $s "SUPERVISION" "Autonomy includes knowing when not to continue" "Recovery is bounded, observable, and subordinate to the safety gates."
Box $s 350 175 260 62 $WHITE $TEAL 1|Out-Null;Text $s "EXECUTE CURRENT PHASE" 365 195 230 20 13 $INK $true 2|Out-Null
$outcomes=@(@("PASS","advance to next phase",$GREEN,95),@("OBSERVATION FAULT","re-observe once",$GOLD,350),@("MOTION / SAFETY FAULT","stop and report",$RED,650))
for($i=0;$i-lt 3;$i++){Rule $s 480 237 ($outcomes[$i][3]+100) 305 $LINE 2 $true|Out-Null;Box $s $outcomes[$i][3] 310 215 105 $WHITE $outcomes[$i][2] 1|Out-Null;Text $s $outcomes[$i][0] ($outcomes[$i][3]+12) 329 191 22 11 $outcomes[$i][2] $true 2|Out-Null;Text $s $outcomes[$i][1] ($outcomes[$i][3]+12) 368 191 38 12 $INK $false 2|Out-Null}
Rule $s 350 360 325 360 $GOLD 2 $false|Out-Null;Rule $s 325 360 325 206 $GOLD 2 $false|Out-Null;Rule $s 325 206 348 206 $GOLD 2 $true|Out-Null;Text $s "bounded retry" 218 270 96 16 10 $GOLD $true 2|Out-Null
Footer $s "RECOVERY AND FAULTS";Notes $s "The supervisor distinguishes success, recoverable observation faults, and unsafe motion faults. Only bounded re-observation is allowed. Safety or motion faults stop execution and produce structured records. This prevents recovery logic from becoming an uncontrolled source of motion."

# Qualification method
$s=Slide;Header $s "VALIDATION METHOD" "A run counts only when the evidence is complete" "The campaign separates controller outcomes from infrastructure failures."
$checks=@(@("CAMERA PROVENANCE","RGB-D estimator source recorded",$BLUE),@("TASK OUTCOME","physical lift and placement pass",$GREEN),@("FAULT LOG","no camera or safety violation",$RED),@("METRICS","attempt count and final error stored",$GOLD))
for($i=0;$i-lt 4;$i++){$y=176+$i*68;Text $s "0$($i+1)" 78 $y 40 22 12 $checks[$i][2] $true|Out-Null;Text $s $checks[$i][0] 140 $y 190 22 12 $INK $true|Out-Null;Text $s $checks[$i][1] 350 $y 500 22 13 $SLATE|Out-Null;Rule $s 78 ($y+40) 870 ($y+40) $LINE 1|Out-Null}
Box $s 185 453 590 39 $INK $INK 1|Out-Null;Text $s "PASS = all gates satisfied in the same experiment" 205 464 550 18 12 $WHITE $true 2|Out-Null
Footer $s "QUALIFICATION PROTOCOL";Notes $s "The qualification gate requires provenance and physical outcome in the same experiment. We record which estimator produced the target, whether the task passed, whether faults occurred, how many attempts were used, and the final placement metric. Infrastructure timeouts are reported separately rather than mislabeled as physical trials."

# Evidence
$s=Slide; Header $s "QUALIFICATION" "Replace 'it worked once' with evidence" "Acceptance required task success and camera-driven provenance."
$stats=@(@("50 / 50","consecutive RGB-D runs",$GREEN),@("7.41 mm","mean final XY error",$BLUE),@("7","robustness scenarios",$GOLD))
for($i=0;$i-lt 3;$i++){$x=48+$i*294;Box $s $x 190 266 178 $WHITE $LINE 1|Out-Null;Text $s $stats[$i][0] ($x+18) 220 230 53 32 $stats[$i][2] $true 2|Out-Null;Text $s $stats[$i][1] ($x+22) 292 222 38 13 $INK $true 2|Out-Null}
Box $s 48 397 854 67 $PALE $PALE 1|Out-Null;Text $s "Tested variation" 70 416 140 18 11 $SLATE $true|Out-Null;Text $s "object color  /  payload  /  friction  /  workspace edge  /  low-contrast rejection" 220 413 660 26 13 $INK $true|Out-Null
Footer $s "VALIDATION";Notes $s "The qualified campaign recorded fifty consecutive camera-driven passes, all on the first attempt. Mean final planar placement error was 7.41 millimeters. Robustness scenarios varied color, payload, friction, and workspace position; low contrast correctly failed closed."

# 11 - Boundary
$s=Slide; Header $s "THE HONEST BOUNDARY" "A strong simulation baseline is not a certified ABB cell" "Simulation validates architecture and behavior; commissioning validates hardware and risk controls."
Box $s 48 182 410 264 $PALE $GREEN 1|Out-Null;Text $s "ACHIEVED IN ISAAC SIM" 75 207 350 22 13 $GREEN $true|Out-Null
Text $s "Rendered RGB-D autonomy`nPhysical-contact grasping`nIK and trajectory preflight`nBounded recovery and verification`nRepeatable qualification" 75 255 340 155 16 $INK|Out-Null
Box $s 502 182 410 264 $PALE $RED 1|Out-Null;Text $s "REQUIRES COMMISSIONING" 529 207 350 22 13 $RED $true|Out-Null
Text $s "Measured hand-eye calibration`nRobotWare / RAPID / EGM setup`nTool and payload identification`nSafety PLC, guarding, E-stop`nRisk assessment and certification" 529 255 340 155 16 $INK|Out-Null
Footer $s "SIMULATION-TO-REAL BOUNDARY";Notes $s "We should not overclaim. The simulation baseline follows a standard robotics workflow, but physical deployment still requires measured frames, ABB controller configuration, networking, payload data, guarding, safety validation, and formal risk assessment."

# Learning and physics
$s=Slide;Header $s "WHERE MACHINE LEARNING FITS" "A learned policy chooses actions; it does not replace physics" "The same simulator resolves contact whether commands come from IK or a neural network."
$chain=@(@("OBSERVATION","RGB-D + robot state",$BLUE),@("DECISION","planner or policy",$TEAL),@("ACTION","joint + gripper targets",$GOLD),@("PHYSICS","drives + contact + gravity",$PURPLE),@("OUTCOME","lift, slip, drop, place",$GREEN))
for($i=0;$i-lt 5;$i++){$x=35+$i*185;Box $s $x 205 160 132 $WHITE $chain[$i][2] 1|Out-Null;Text $s $chain[$i][0] ($x+10) 226 140 20 11 $chain[$i][2] $true 2|Out-Null;Text $s $chain[$i][1] ($x+12) 270 136 40 11 $INK $false 2|Out-Null;if($i-lt 4){Rule $s ($x+160) 271 ($x+184) 271 $LINE 2 $true|Out-Null}}
Box $s 105 390 750 65 $PALE $PALE 1|Out-Null;Text $s "Imitation learning copies successful decisions. Reinforcement learning improves decisions from rewards. PhysX still determines whether every attempted grasp actually works." 135 406 690 38 13 $INK $true 2|Out-Null
Footer $s "POLICY-PHYSICS INTERFACE";Notes $s "Machine learning changes the decision source, not the physical world. A learned policy outputs actions. Actuator models and PhysX then determine motion, contact, slip, and success. Imitation learning trains from expert state-action examples; reinforcement learning updates behavior from rewards after the simulator advances."

# AI roadmap
$s=Slide; Header $s "NEXT / LEARNING" "The system is now an expert-data engine" "Learning can improve decisions while physics and safety remain authoritative."
$flow=@(@("RECORD","RGB-D + state + actions",$BLUE),@("IMITATE","behavior cloning",$TEAL),@("CORRECT","DAgger",$GREEN),@("IMPROVE","residual RL",$GOLD),@("TRANSFER","domain randomization",$PURPLE))
for($i=0;$i-lt 5;$i++){$x=35+$i*185;Box $s $x 208 160 126 $WHITE $flow[$i][2] 1|Out-Null;Text $s $flow[$i][0] ($x+10) 229 140 20 12 $flow[$i][2] $true 2|Out-Null;Text $s $flow[$i][1] ($x+12) 273 136 38 11 $INK $false 2|Out-Null;if($i-lt 4){Rule $s ($x+160) 271 ($x+184) 271 $LINE 2 $true|Out-Null}}
Box $s 146 391 668 60 $INK $INK 1|Out-Null;Text $s "Policy proposes actions. PhysX resolves contact. Safety gates retain authority." 175 408 610 24 14 $WHITE $true 2|Out-Null
Footer $s "AI ROADMAP";Notes $s "The immediate AI opportunity is expert-data generation. Record synchronized observations, state, commands, contacts, and outcomes. Start with imitation learning, use DAgger for learner-visited states, and introduce residual RL within bounded actions. The policy never replaces the physics engine or safety envelope."

# 13 - Close
$s=Slide $INK;Pic $s $release 0 0 960 540|Out-Null;$shade=Box $s 0 0 960 540 $INK $INK;$shade.Fill.Transparency=.16
Box $s 70 80 820 380 $WHITE $WHITE 1|Out-Null
Text $s "THE TAKEAWAY" 105 116 750 20 11 $TEAL $true 2|Out-Null
Text $s "Autonomy was not one algorithm." 105 170 750 48 30 $INK $true 2|Out-Null
Text $s "It was the disciplined removal of assumptions." 105 226 750 48 27 $TEAL $true 2|Out-Null
Rule $s 205 307 755 307 $GOLD 4|Out-Null
Text $s "geometry  /  contact  /  motion  /  perception  /  planning  /  verification" 130 348 700 46 14 $SLATE $true 2|Out-Null
Text $s "Questions" 380 414 200 28 18 $INK $true 2|Out-Null
Notes $s "The final result came from removing assumptions in a controlled sequence while preserving each verified layer. That gives us three assets for future AI work: a physically grounded expert, an evaluator, and a safety envelope."

$outDir=Split-Path -Parent $OutputPath;if(-not(Test-Path -LiteralPath $outDir)){New-Item -ItemType Directory -Path $outDir|Out-Null}
$deck.SaveAs($OutputPath,24);$deck.SaveAs($PdfPath,32);$deck.Close();$ppt.Quit()
[System.Runtime.InteropServices.Marshal]::ReleaseComObject($deck)|Out-Null;[System.Runtime.InteropServices.Marshal]::ReleaseComObject($ppt)|Out-Null
Write-Output $OutputPath;Write-Output $PdfPath

"""Render the complete right-arm task sweep and physical pickup boundary."""

import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "initial_yumi" / "right_arm_full_task_workspace_25mm.json"
OUT = ROOT / "images" / "yumi_right_arm_full_task_workspace.png"
SUMMARY = ROOT / "images" / "yumi_right_arm_full_task_workspace.json"


def font(size, bold=False):
    return ImageFont.truetype(f"C:/Windows/Fonts/{'arialbd.ttf' if bold else 'arial.ttf'}", size)


d = json.loads(DATA.read_text(encoding="utf-8"))
results = d["results"]
feasible = {tuple(item["xy_m"]) for item in d["feasible"]}
W,H = 2200,1700
image = Image.new("RGB",(W,H),(250,251,252))
draw = ImageDraw.Draw(image,"RGBA")
plot=(225,205,2045,1500)
xmin,xmax,ymin,ymax=-0.30,0.65,-0.60,0.35


def p(q):
    x,y=q
    return (plot[0]+(x-xmin)/(xmax-xmin)*(plot[2]-plot[0]),plot[3]-(y-ymin)/(ymax-ymin)*(plot[3]-plot[1]))


draw.text((plot[0],42),"Right-arm full task workspace",fill=(28,39,48),font=font(55,True))
draw.text((plot[0],112),"Complete pickup–lift–transport–place screen • 25 mm full-table grid",fill=(91,103,113),font=font(29))
for i in range(-30,66,5):
    x=i/100
    px,_=p((x,0)); draw.line((px,plot[1],px,plot[3]),fill=(222,227,231),width=2)
    if i%10==0: draw.text((px-25,plot[3]+17),f"{x:.1f}",fill=(91,103,113),font=font(21))
for i in range(-60,36,5):
    y=i/100
    _,py=p((0,y)); draw.line((plot[0],py,plot[2],py),fill=(222,227,231),width=2)
    if i%10==0: draw.text((plot[0]-72,py-12),f"{y:.1f}",fill=(91,103,113),font=font(21))
draw.rectangle(plot,outline=(145,155,164),width=3)

# Show every tested cell subtly, then the task-feasible cells strongly.
for item in results:
    x,y=p(item["xy_m"])
    if item["feasible"]:
        draw.ellipse((x-8,y-8,x+8,y+8),fill=(38,139,133,220))
    else:
        draw.ellipse((x-2,y-2,x+2,y+2),fill=(165,174,181,95))

polygon=[
 (0.285,-0.200),(0.290,-0.250),(0.330,-0.280),(0.360,-0.280),(0.380,-0.265),
 (0.395,-0.250),(0.410,-0.230),(0.430,-0.185),(0.425,-0.160),(0.415,-0.130),
 (0.400,-0.110),(0.385,-0.090),(0.375,-0.085),(0.370,-0.085),(0.360,-0.085),
 (0.345,-0.090),(0.330,-0.110),(0.310,-0.130),(0.305,-0.140),
]
poly=[p(q) for q in polygon]
draw.polygon(poly,fill=(0,120,105,60))
draw.line(poly+[poly[0]],fill=(0,93,80,255),width=9,joint="curve")
for q in polygon:
    x,y=p(q);draw.ellipse((x-7,y-7,x+7,y+7),fill=(18,54,70),outline=(255,255,255),width=2)

target=(0.365,-0.060);tx,ty=p(target)
draw.polygon([(tx,ty-15),(tx+15,ty),(tx,ty+15),(tx-15,ty)],fill=(0,120,95))
draw.text((tx+24,ty-20),"Placement target",fill=(0,100,79),font=font(24,True))
failure=(0.370,-0.080);fx,fy=p(failure)
draw.line((fx-12,fy-12,fx+12,fy+12),fill=(213,94,0),width=7)
draw.line((fx-12,fy+12,fx+12,fy-12),fill=(213,94,0),width=7)

draw.text(((plot[0]+plot[2])//2-90,H-120),"x position (m)",fill=(28,39,48),font=font(29,True))
draw.text((35,(plot[1]+plot[3])//2),"y position (m)",fill=(28,39,48),font=font(29,True))
legend=(340,1530,1935,1660)
draw.rounded_rectangle(legend,radius=16,fill=(255,255,255,245),outline=(210,217,222),width=2)
x=legend[0]+35
draw.ellipse((x,legend[1]+45,x+18,legend[1]+63),fill=(38,139,133));draw.text((x+32,legend[1]+40),"Complete-task feasible grid",fill=(35,43,50),font=font(23));x+=410
draw.rectangle((x,legend[1]+42,x+25,legend[1]+66),fill=(0,120,105,60),outline=(0,93,80),width=4);draw.text((x+40,legend[1]+40),"Physically validated pickup region",fill=(35,43,50),font=font(23));x+=520
draw.ellipse((x,legend[1]+50,x+5,legend[1]+55),fill=(165,174,181));draw.text((x+22,legend[1]+40),f"Rejected grid cells ({d['candidate_count']-d['feasible_count']:,})",fill=(35,43,50),font=font(23))

image.save(OUT,quality=96)
summary={
 "complete":True,"arm":"right","grid_step_m":d["grid_step_m"],"tested_cells":d["candidate_count"],
 "complete_task_feasible_cells":d["feasible_count"],
 "screened_feasible_extent_xy_m":[min(q[0] for q in feasible),max(q[0] for q in feasible),min(q[1] for q in feasible),max(q[1] for q in feasible)],
 "physically_validated_boundary_xy_m":polygon,
 "target_or_beyond_feasible_cells":sum(1 for q in feasible if q[1]>=target[1]),
 "screen_requirements":["approach IK","upright/4/6 degree grasp IK","lift IK","loaded transport IK","place IK","TCP collision preflight","link collision preflight"],
}
SUMMARY.write_text(json.dumps(summary,indent=2),encoding="utf-8")
print(OUT)

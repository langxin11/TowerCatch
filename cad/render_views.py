"""Render the seated CAD assembly; all pictured geometry comes from build('parallel')."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import vtk
import cadquery as cq
from PIL import Image, ImageDraw, ImageFont

try:
    from .assembly import build, measure_seat
    from .catch_geometry import (
        BOOSTER_X, FULL_STACK_HEIGHT, HINGE_OFFSET_Y, HINGE_X, HINGE_Z, RAIL_TOP_Z,
        SHELL_RADIUS, TOWER_HEIGHT, TOWER_CENTRE_X, TOWER_BASE_WIDTH,
    )
except ImportError:
    from assembly import build, measure_seat
    from catch_geometry import (
        BOOSTER_X, FULL_STACK_HEIGHT, HINGE_OFFSET_Y, HINGE_X, HINGE_Z, RAIL_TOP_Z,
        SHELL_RADIUS, TOWER_HEIGHT, TOWER_CENTRE_X, TOWER_BASE_WIDTH,
    )

ROOT = Path(__file__).resolve().parent


def mesh(shape):
    if hasattr(shape, 'val'):
        shape = shape.val()
    # OCC attaches triangulations to source topology. Mesh an independent copy
    # so later dimensional checks continue to use exact, unmeshed B-reps.
    shape = shape.copy(mesh=False)
    vertices, triangles = shape.tessellate(0.18, 0.12)
    points = vtk.vtkPoints()
    for v in vertices:
        points.InsertNextPoint(v.x, v.y, v.z)
    cells = vtk.vtkCellArray()
    for face in triangles:
        cells.InsertNextCell(3, face)
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    data.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(data)
    normals.SetFeatureAngle(38)
    normals.Update()
    return normals.GetOutput()


def actors(parts):
    result = []
    for shape, name, loc, color in parts:
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(mesh(shape.moved(loc)))
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        prop = actor.GetProperty()
        rgba = color.toTuple() if color else (0.6, 0.65, 0.7, 1)
        prop.SetColor(*rgba[:3])
        prop.SetInterpolationToPhong()
        prop.SetAmbient(0.22)
        prop.SetDiffuse(0.74)
        prop.SetSpecular(0.55 if '/booster/' in name else 0.30)
        prop.SetSpecularPower(65)
        result.append(actor)
    return result


def render(scene, path, position, target, scale, size, up=(0,0,1)):
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.91, 0.935, 0.95)
    renderer.SetBackground2(0.985, 0.989, 0.99)
    renderer.GradientBackgroundOn()
    renderer.SetUseFXAA(True)
    for actor in scene:
        renderer.AddActor(actor)
    renderer.AutomaticLightCreationOff()
    for pos, intensity in [((3500,-4000,5500),0.85), ((-1500,2200,4000),0.50), ((4000,2600,1800),0.40)]:
        light = vtk.vtkLight()
        light.SetPosition(*pos)
        light.SetFocalPoint(*target)
        light.SetIntensity(intensity)
        renderer.AddLight(light)
    cam = renderer.GetActiveCamera()
    cam.SetPosition(*position)
    cam.SetFocalPoint(*target)
    cam.SetViewUp(*up)
    cam.ParallelProjectionOn()
    cam.SetParallelScale(scale)
    renderer.ResetCameraClippingRange()
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(*size)
    window.SetMultiSamples(8)
    window.AddRenderer(renderer)
    window.Render()
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.ReadFrontBufferOff()
    capture.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(path))
    writer.SetInputConnection(capture.GetOutputPort())
    writer.Write()
    window.Finalize()


def caption_font(size):
    candidates = [
        Path('C:/Windows/Fonts/msyh.ttc'),
        Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),
    ]
    font_path = next((p for p in candidates if p.exists()), None)
    return ImageFont.truetype(str(font_path), size) if font_path else ImageFont.load_default(size=size)


def label(path, title, subtitle):
    picture = Image.open(path).convert('RGB')
    draw = ImageDraw.Draw(picture)
    if path.name in ('side.png', 'catch_detail.png', 'plan.png', 'carriage_detail.png', 'buffer_detail.png'):
        draw.rectangle((0,0,picture.width,145), fill='#F8FAFB')
    draw.text((54,38), title, font=caption_font(38), fill='#263C48')
    draw.text((56,94), subtitle, font=caption_font(24), fill='#5F737F')
    picture.save(path)


def annotate_height(path, centre_z, scale):
    picture = Image.open(path).convert('RGB')
    draw = ImageDraw.Draw(picture)
    px = picture.height / (2 * scale)
    rail_height = HINGE_Z + RAIL_TOP_Z
    for value, caption in ((TOWER_HEIGHT, '塔顶'), (FULL_STACK_HEIGHT, '整箭高度基准'),
                           (rail_height, f'承力轨面 · 塔高 {rail_height/TOWER_HEIGHT:.1%}')):
        row = round(picture.height / 2 - (value - centre_z)*px)
        for x in range(635, 1000, 22):
            draw.line((x,row,x+12,row), fill='#71848E', width=2)
        text_row = row-190 if value == rail_height else row-20
        if value == rail_height:
            draw.line([(995,row),(995,text_row+20),(1010,text_row+20)],fill='#71848E',width=2)
        draw.text((1020,text_row), f'{caption}   {value:g} mm', font=caption_font(26), fill='#304957')
    picture.save(path)


def annotate_plan(path, centre_x, scale, base_center_x, base_size):
    """Dimension the square footprint in the same orthographic projection."""
    picture = Image.open(path).convert('RGB')
    draw = ImageDraw.Draw(picture)
    px = picture.height / (2 * scale)
    def project(x, y):
        return (round(picture.width/2-y*px), round(picture.height/2-(x-centre_x)*px))
    half = base_size/2
    left, bottom = project(base_center_x-half, half)
    right, _ = project(base_center_x-half, -half)
    ink = '#267994'
    dim_y = bottom+65
    for x in (left, right):
        draw.line((x,bottom+10,x,dim_y+12),fill=ink,width=2)
        draw.line((x-8,dim_y+8,x+8,dim_y-8),fill=ink,width=3)
    draw.line((left,dim_y,right,dim_y),fill=ink,width=2)
    text = f'方形塔基 {base_size:.0f} × {base_size:.0f} mm'
    font = caption_font(27)
    width = draw.textlength(text,font=font)
    draw.text(((left+right-width)/2,dim_y+15),text,font=font,fill=ink)
    origin = (230, picture.height-140)
    for end, caption in (((130,origin[1]),'+Y'),((origin[0],origin[1]-100),'+X')):
        draw.line((origin,end),fill=ink,width=4)
        draw.ellipse((end[0]-4,end[1]-4,end[0]+4,end[1]+4),fill=ink)
        label_pos = (end[0] - 44 if caption == '+Y' else end[0] + 10, end[1] - 15)
        draw.text(label_pos, caption, font=caption_font(24), fill=ink)
    picture.save(path)


def carriage_context(parts):
    """Isolate the moving wrap frame and its local fixed guide interfaces."""
    moving = [part for part in parts if '/carriage/' in part[1]]
    if not moving:
        raise ValueError('Moving carriage is missing from the assembly')
    bounds = [shape.moved(loc).BoundingBox() for shape, _, loc, _ in moving]
    zmin, zmax = min(b.zmin for b in bounds), max(b.zmax for b in bounds)
    clip = cq.Workplane('XY').box(2400, 2400, zmax-zmin+180).translate(
        (TOWER_CENTRE_X, 0, (zmin+zmax)/2)).val()
    context = list(moving)
    for shape, name, loc, color in parts:
        if '/tower/' not in name:
            continue
        if not any(tag in name for tag in ('tower_rhs_columns', 'guide', 'locking', 'rack')):
            continue
        cut = shape.moved(loc).intersect(clip)
        if cut.Solids():
            context.append((cut, name, cq.Location(), color))
    target = (TOWER_CENTRE_X, 0, (zmin+zmax)/2)
    scale = max(620, (zmax-zmin)*0.72)
    return context, target, scale


def render_tower_joints(parts, output):
    mast = []
    chord_levels = []
    for shape, name, loc, color in parts:
        if '/tower/' not in name:
            continue
        part = (shape, name, loc, color)
        mast.append(part)
        if name.endswith('/tower_horizontal_rings'):
            chord_levels = sorted({round(s.Center().z, 5) for s in shape.moved(loc).Solids()})

    bay_centres = [(lo+hi)/2 for lo,hi in zip(chord_levels, chord_levels[1:])]
    bay_z = min(bay_centres, key=lambda z: abs(z-HINGE_Z))
    mast_scene = actors(mast)
    # A slightly oblique view picks out the front gussets against the rear face.
    render(mast_scene, output/'tower_v_detail.png', (5060,-60,bay_z-80),
           (85,0,bay_z), 196, (1480,900))
    width, height = 840, 860
    header = 150
    picture = Image.new('RGB', (2*width, height+header), '#F8FAFB')
    with TemporaryDirectory(dir=output) as directory:
        view = Path(directory) / 'panel.png'
        render(mast_scene, view, (5000,0,bay_z), (85,0,bay_z), 342, (width,height))
        with Image.open(view) as panel:
            picture.paste(panel, (0, header))
        carriage, target, carriage_scale = carriage_context(parts)
        render(actors(carriage), view, (target[0]+1800,-2700,target[2]+800),
               target, carriage_scale, (width,height))
        with Image.open(view) as panel:
            picture.paste(panel, (width, header))
    draw = ImageDraw.Draw(picture)
    draw.text((48,25), '固定塔架与随动滑架', font=caption_font(40), fill='#263C48')
    draw.text((50,97), '塔面正视 · V 形斜撑与中央节点板', font=caption_font(25), fill='#465E6C')
    draw.text((width+38,97), '包塔框架 · 导向滑靴与锁定接口', font=caption_font(25), fill='#465E6C')
    draw.line((width,header,width,picture.height), fill='#CED7DB', width=2)
    picture.save(output/'tower_joints.png')


def render_details(parts, output):
    carriage, target, scale = carriage_context(parts)
    render(actors(carriage), output/'carriage_detail.png',
           (target[0]+1800,-2700,target[2]+800), target, scale, (1800,1500))
    label(
        output / 'carriage_detail.png',
        '包塔随动滑架与上下同轴承重座',
        '上下横梁双轴承座 + 双后立柱分担承重 · 滑靴导向与插销锁定',
    )

    cassette = [part for part in parts if '/left_arm/' in part[1] and 'shell_buffer' in part[1]]
    # A translucent, cropped piece of the actual tank keeps the two cylinder
    # axes legible without hiding the full length of the buffer cassette.
    tank_clip = cq.Workplane('XY').box(400,400,220).translate((BOOSTER_X,0,HINGE_Z)).val()
    tank_parts = []
    for shape, name, loc, color in parts:
        if name.endswith('/booster_upper_tank'):
            tank_parts.append((shape.moved(loc).intersect(tank_clip), name, cq.Location(), color))
    buffer_scene = actors(cassette)
    for actor in actors(tank_parts):
        actor.GetProperty().SetOpacity(0.23)
        buffer_scene.append(actor)
    target = (BOOSTER_X, 105, HINGE_Z+5)
    render(buffer_scene, output/'buffer_detail.png', (BOOSTER_X+1100,-1700,HINGE_Z+650),
           target, 300, (1800,1150))
    label(
        output / 'buffer_detail.png',
        '500 mm 长条凸弧缓冲盒',
        '轴沿 +X · YZ 截面 R100 · 壳体半透明显示名义切点',
    )


def render_root_detail(parts, output):
    """Show the actual rotating root and the local non-rotating drive mount.

    Crop copies of world solids only; the source assembly stays untouched.
    The +Y camera puts the heel/diagonal in front of the drive, and the
    orthographic side panel makes their shared attachment faces legible.
    """
    clip = cq.Workplane('XY').box(900, 380, 460).translate(
        (HINGE_X+310, HINGE_OFFSET_Y+25, HINGE_Z-55)).val()
    context, placed = [], {}
    for shape, name, loc, color in parts:
        leaf = name.rsplit('/', 1)[-1]
        relevant = ('/left_arm/' in name or
                    ('/carriage/' in name and
                     (leaf.startswith('drive_left_') or leaf == 'carriage_wrap_frame')))
        if not relevant:
            continue
        world = shape.moved(loc)
        world = world.val() if hasattr(world, 'val') else world
        placed[leaf] = world
        cut = world.intersect(clip)
        if cut.Solids():
            context.append((cut, name, cq.Location(), color))
    for required in ('left_root_deep_heel', 'left_root_diagonal_brace'):
        if required not in placed:
            raise ValueError(f'Missing rotating root component: {required}')
    width, height, header, footer = 1200, 900, 180, 150
    picture = Image.new('RGB', (width*2, height+header+footer), '#F8FAFB')
    target = (HINGE_X+290, HINGE_OFFSET_Y, HINGE_Z-50)
    scale = 310
    views = [((target[0]+1100,target[1]+2400,target[2]+650), '斜视 · 空间桁架臂根与上下框架承重座'),
             ((target[0],target[1]+3000,target[2]), '正侧视 · 上下同轴支承与根部三角斜撑')]
    scene = actors(context)
    for actor, part in zip(scene, context):
        if part[1].endswith('/carriage_wrap_frame'):
            actor.GetProperty().SetOpacity(0.16)
    def project(point, position, offset):
        # VTK parallel-camera basis, matching render() exactly.
        forward = (cq.Vector(target)-cq.Vector(position)).normalized()
        right = forward.cross(cq.Vector(0,0,1)).normalized()
        up = right.cross(forward)
        delta = cq.Vector(point)-cq.Vector(target)
        pixels = height/(2*scale)
        return (round(offset+width/2+delta.dot(right)*pixels),
                round(header+height/2-delta.dot(up)*pixels))
    with TemporaryDirectory(dir=output) as directory:
        for index,(position,_) in enumerate(views):
            path = Path(directory)/f'root_{index}.png'
            render(scene,path,position,target,scale,(width,height))
            with Image.open(path) as panel:
                picture.paste(panel,(index*width,header))
    draw = ImageDraw.Draw(picture)
    draw.text((45,24),'三弦空间桁架臂根 · 上下同轴框架承重座',font=caption_font(40),fill='#263C48')
    draw.text(
        (47, 85),
        '实际实体局部裁切 · 滑架半透明以显示上下承重座与旁路立柱 · 平行捕获姿态',
        font=caption_font(26),
        fill='#5F737F',
    )
    for index,(position,caption) in enumerate(views):
        offset=index*width
        draw.text((offset+35,137),caption,font=caption_font(26),fill='#304957')
        tags = [('left_root_deep_heel','随臂旋转：下部框架承重过渡座',(offset+25,header+695),'#A06316'),
                ('left_root_diagonal_brace','随臂旋转：根部三角下斜撑（含端套）',(offset+670,header+695),'#A06316'),
                ('left_hinge_hub','臂根动力/圆杆承插过渡座',(offset+35,header+65),'#A06316'),
                ('drive_left_upper_bearing_mount','滑架上横梁同轴轴承座',(offset+650,header+65),'#386F88'),
                (
                    'drive_left_frame_pillars',
                    '双后立柱 + 下推力轴承座（旁路电机）',
                    (offset + 25, header + 775),
                    '#386F88',
                )]
        for name,text,anchor,ink in tags:
            centre=placed[name].Center()
            point=project((centre.x,centre.y,centre.z),position,offset)
            font=caption_font(25)
            tw=draw.textlength(text,font=font)
            end=(anchor[0]+tw/2,anchor[1]+18)
            draw.line([point,end],fill=ink,width=2)
            draw.ellipse((point[0]-4,point[1]-4,point[0]+4,point[1]+4),fill=ink)
            draw.rectangle((anchor[0]-7,anchor[1]-4,anchor[0]+tw+7,anchor[1]+36),fill='#F8FAFB')
            draw.text(anchor,text,font=font,fill=ink)
    draw.line((width,header,width,picture.height-footer),fill='#CED7DB',width=2)
    draw.text(
        (45, header + height + 25),
        '主承力路径：空间桁架抱臂 → 上耳板转毂 + 下延伸同轴轴套 → 滑架上下横梁轴承座及后侧双立柱。',
        font=caption_font(27),
        fill='#A06316',
    )
    draw.text(
        (45, header + height + 78),
        '电机解耦保护：回转电机居中仅输出扭矩，竖向载荷与倾覆弯矩由上下轴承座直接传至滑架主框。',
        font=caption_font(27),
        fill='#386F88',
    )
    picture.save(output/'root_detail.png')


def render_catch_section(parts, output):
    """Boolean-section every component at the vehicle axis, including its shell.

    A 0.4 mm slice is used rather than hiding foreground actors. Thus the
    foot, bracket, tank frame and arm shown here are all real cut solids.
    """
    centre_z, scale = HINGE_Z + 65, 245
    slab = cq.Workplane('XY').box(0.4, 1000, 500).translate(
        (BOOSTER_X, 0, centre_z)).val()
    sliced = []
    for shape, name, loc, color in parts:
        if '/tower/' in name or '/carriage/' in name:
            continue
        world = shape.moved(loc)
        world = world.val() if hasattr(world, 'val') else world
        cut = world.intersect(slab)
        if cut.Solids():
            sliced.append((cut, name, cq.Location(), color))
    path = output/'catch_detail.png'
    render(actors(sliced), path, (BOOSTER_X+3000,0,centre_z),
           (BOOSTER_X,0,centre_z), scale, (2000,1400))
    label(path, '落座剖面 · 外伸支座与向下圆柱支脚',
          f'沿 X = {BOOSTER_X:g} mm 剖切，朝塔架观察。轨下支座位于剖面前后。')
    picture = Image.open(path).convert('RGB')
    draw = ImageDraw.Draw(picture)
    px = picture.height/(2*scale)
    def project(y,z):
        return (round(picture.width/2+y*px), round(picture.height/2-(z-centre_z)*px))
    placed = {n.rsplit('/',1)[-1]: s.moved(loc) for s,n,loc,_ in parts}
    rail_z = placed['left_bearing_rail'].BoundingBox().zmax
    foot = placed['booster_left_catch_foot'].BoundingBox()
    foot_y = (foot.ymin+foot.ymax)/2
    ink = '#267994'
    def leader(point, elbow, anchor, text):
        draw.line([point,elbow,anchor], fill=ink,width=3)
        draw.ellipse((point[0]-5,point[1]-5,point[0]+5,point[1]+5),fill=ink)
        font = caption_font(27)
        w = draw.textlength(text,font=font)
        draw.rectangle((anchor[0]-8,anchor[1]-5,anchor[0]+w+8,anchor[1]+40),fill='#F8FAFB')
        draw.text(anchor,text,font=font,fill=ink)
    leader(project(-foot_y,rail_z+35),(325,275),(70,260),'外置承力支架')
    leader(project(foot_y,rail_z+7),(1650,365),(1580,345),'Ø28 圆形支脚')
    leader(project(foot_y,rail_z),(1690,600),(1580,600),'脚底与轨面接触')
    leader(project(SHELL_RADIUS,HINGE_Z),(1615,980),(1510,980),'凸弧侧向缓冲层')
    leader(project(115,rail_z+35),(1195,235),(785,200),'助推器壳体 / 承力环框')
    draw.text(
        (65, 1315),
        f'实测脚底 Z {foot.zmin:.3f}  |  轨面 Z {rail_z:.3f}  |  垂直接触间隙 {foot.zmin - rail_z:.3f}',
        font=caption_font(26),
        fill='#304957',
    )
    picture.save(path)


def render_offset_plan(output):
    """Three true orthographic projections of independently placed CAD poses."""
    width,height,header,footer = 900,1100,185,235
    canvas = Image.new('RGB',(width*3,height+header+footer),'#F8FAFB')
    draw = ImageDraw.Draw(canvas)
    draw.text((48,25),'纵向偏移落座 · -80 / 0 / +80 mm',font=caption_font(40),fill='#263C48')
    draw.text(
        (50, 91),
        '在支脚中部水平剖切 · 蓝圈为圆柱支脚 · +X 向上 / +Y 向左 · 尺寸单位 mm',
        font=caption_font(27),
        fill='#5F737F',
    )
    scale, target_x = 335, BOOSTER_X-10
    px = height/(2*scale)
    with TemporaryDirectory(dir=output) as directory:
        for index,offset in enumerate((-80,0,80)):
            parts = list(build('parallel',booster_offset_x=offset))
            reference_foot = next(s.moved(loc) for s,n,loc,_ in parts
                                  if n.endswith('/booster_left_catch_foot')).BoundingBox()
            clip_top = (reference_foot.zmin+reference_foot.zmax)/2
            clip_bottom = HINGE_Z-128
            # Crop the local catch region from actual solids. Removing tank
            # above this horizontal plane exposes both feet in the top view.
            local = cq.Workplane('XY').box(650,650,clip_top-clip_bottom).translate(
                (target_x,0,(clip_top+clip_bottom)/2)).val()
            cropped, placed = [], {}
            for shape,name,loc,color in parts:
                if '/tower/' in name or '/carriage/' in name:
                    continue
                world = shape.moved(loc)
                world = world.val() if hasattr(world,'val') else world
                placed[name.rsplit('/',1)[-1]] = world
                cut = world.intersect(local)
                if cut.Solids():
                    cropped.append((cut,name,cq.Location(),color))
            panel = Path(directory)/f'{offset}.png'
            render(actors(cropped),panel,(target_x,0,6000),(target_x,0,HINGE_Z),scale,(width,height),up=(1,0,0))
            canvas.paste(Image.open(panel),(index*width,header))
            draw.rectangle((index*width+35,header+12,index*width+355,header+66),fill='#F8FAFB')
            offset_label = f'{offset:+d}' if offset else '0'
            draw.text(
                (index * width + 50, header + 20),
                f'ΔX = {offset_label} mm',
                font=caption_font(33),
                fill='#263C48',
            )
            foot = placed['booster_left_catch_foot'].BoundingBox()
            rail = placed['left_bearing_rail'].BoundingBox()
            measured = measure_seat(placed['booster_left_catch_foot'], placed['left_bearing_rail'])
            low, high = measured.x_min_gap, measured.x_max_gap
            lateral = min(measured.y_min_gap, measured.y_max_gap)
            def project(x,y):
                return (round(index*width+width/2-y*px),round(header+height/2-(x-target_x)*px))
            ink = '#267994'
            # Centrelines locate the unshifted rail datum and actual vehicle.
            for x,color in ((BOOSTER_X,'#A8B6BD'),(BOOSTER_X+offset,ink)):
                p,q=project(x,-280),project(x,280)
                for at in range(min(p[0],q[0]),max(p[0],q[0]),20):
                    draw.line((at,p[1],at+10,p[1]),fill=color,width=2)
            for side in ('left', 'right'):
                circle = placed[f'booster_{side}_catch_foot'].BoundingBox()
                draw.ellipse([project(circle.xmax,circle.ymax), project(circle.xmin,circle.ymin)],
                             outline=ink, width=3)
            y = 230
            for x0,x1,text in ((rail.xmin,foot.xmin,f'{low:.0f}'),(foot.xmax,rail.xmax,f'{high:.0f}')):
                p,q=project(x0,y),project(x1,y)
                draw.line([p,q],fill=ink,width=3)
                for point in (p,q):
                    draw.line((point[0]-9,point[1],point[0]+9,point[1]),fill=ink,width=3)
                draw.text((p[0]-50,(p[1]+q[1])/2-18),text,font=caption_font(25),fill=ink)
            bottom=header+height+22
            for row,text in enumerate((f'平轨 X 范围 {rail.xmin:.0f}–{rail.xmax:.0f}',
                                       f'支脚 X 范围 {foot.xmin:.0f}–{foot.xmax:.0f}',
                                       f'轨端余量 −X / +X：{low:.0f} / {high:.0f}',
                                       f'横向余量 {lateral:.0f} · 接触面积 {measured.area:.2f} mm²')):
                draw.text((index*width+38,bottom+row*43),text,font=caption_font(25),fill='#304957')
            if index:
                draw.line((index*width,header,index*width,canvas.height),fill='#CED7DB',width=2)
    canvas.save(output/'offset_plan.png')


def main():
    output = ROOT / 'exports'
    output.mkdir(exist_ok=True)
    parts = list(build('parallel'))
    scene = actors(parts)
    centre_z = TOWER_HEIGHT / 2
    scale = centre_z + 350
    render(
        scene,
        output / 'overview.png',
        (4400, -5700, centre_z + 1750),
        (550, 0, centre_z),
        centre_z + 500,
        (1800, 2200),
    )
    label(output/'overview.png', '一级助推器回收概念', '75% 塔高落座 · 三弦空间桁架抱臂 · 同轴双支承包塔滑架')
    render(scene, output/'side.png', (670,-7000,centre_z), (670,0,centre_z), scale, (1800,2200))
    label(output/'side.png', '回收侧视与塔高', '整箭高度自地面基准计，上面级仅计入尺寸')
    annotate_height(output/'side.png', centre_z, scale)
    render_root_detail(parts, output)
    render_catch_section(parts, output)
    render_offset_plan(output)
    # Include the entire broad square foundation and the mechanism reach.
    # Looking down from +Z with +X upwards places +Y on the left.
    base_center_x, base_size = TOWER_CENTRE_X, TOWER_BASE_WIDTH
    plan_centre_x, plan_scale = 500.0, 1450.0
    render(
        scene,
        output / 'plan.png',
        (plan_centre_x, 0, 6500),
        (plan_centre_x, 0, 1200),
        plan_scale,
        (1900, 2200),
        up=(1, 0, 0),
    )
    label(output/'plan.png', '俯视 · 平行捕获姿态', '实体 CAD 装配 / 正交投影')
    annotate_plan(output/'plan.png',plan_centre_x,plan_scale,base_center_x,base_size)
    if '--changed-only' not in sys.argv:
        render_tower_joints(parts, output)
        render_details(parts, output)
    print('Rendered overview, side, catch_detail, plan, offset_plan and root_detail PNGs.')


if __name__ == '__main__':
    main()

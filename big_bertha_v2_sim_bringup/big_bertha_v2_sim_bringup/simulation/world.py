"""Create an offline indoor maze for driving and LiDAR visualization."""


def maze_wall_segments(size=10.0):
    """Return wall names, centres and dimensions in metres, including openings."""
    if size < 8.0:
        raise ValueError('The maze needs a room at least 8 m wide')
    half = size / 2.0
    width, height = .08, .7
    walls = [
        ('WallNorth', (0, half, height / 2), (size, width, height)),
        ('WallSouth', (0, -half, height / 2), (size, width, height)),
        ('WallEast', (half, 0, height / 2), (width, size, height)),
        ('WallWest', (-half, 0, height / 2), (width, size, height)),
    ]
    # Passages are 1.6 m wide; the centre starts clear for teleoperation.
    # Asymmetric openings produce turns and alternate routes through the maze.
    opening_half = .8
    for axis, fixed, openings, prefix in [
        ('x', -2.0, (-3.2, 3.2), 'MazeWest'),
        ('x', 2.0, (0.0, 3.2), 'MazeEast'),
        ('y', -2.0, (-3.2, 0.0, 3.2), 'MazeSouth'),
        ('y', 2.0, (-3.2, 0.0, 3.2), 'MazeNorth'),
    ]:
        cursor = -half
        for index, centre in enumerate((*openings, half + opening_half)):
            stop = min(half, centre - opening_half)
            length = stop - cursor
            if length > 1e-6:
                middle = (cursor + stop) / 2
                position = (fixed, middle, height / 2) if axis == 'x' else (middle, fixed, height / 2)
                dimensions = (width, length, height) if axis == 'x' else (length, width, height)
                walls.append((f'{prefix}_{index}', position, dimensions))
            cursor = centre + opening_half
    return walls


def create_room(stage, size=10.0):
    """Add visual floor tiles, walls and a visual goal marker."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    root = '/World/Room'
    UsdGeom.Xform.Define(stage, root)
    material_root = root + '/Materials'
    UsdGeom.Scope.Define(stage, material_root)

    def material(name, color):
        path = material_root + '/' + name
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + '/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.85)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        return mat

    dark = material('FloorDark', (0.19, 0.23, 0.27))
    light = material('FloorLight', (0.34, 0.39, 0.42))
    wall = material('Walls', (0.49, 0.55, 0.57))
    goal = material('Goal', (0.12, 0.65, 0.28))

    def cube(name, position, dimensions, color, collision):
        prim = UsdGeom.Cube.Define(stage, root + '/' + name)
        prim.CreateSizeAttr(1.0)
        prim.AddTranslateOp().Set(Gf.Vec3d(*position))
        prim.AddScaleOp().Set(Gf.Vec3f(*dimensions))
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(color)
        if collision:
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        return prim

    # Visual-only tiles sit just above the existing friction-configured ground.
    cells = int(size)
    for x in range(cells):
        for y in range(cells):
            cube(f'Tile_{x}_{y}', (x - cells / 2 + .5, y - cells / 2 + .5, .0005),
                 (1.0, 1.0, .001), light if (x + y) % 2 else dark, False)

    for name, position, dimensions in maze_wall_segments(size):
        cube(name, position, dimensions, wall, True)
    # A visual marker for a potential destination; it does not affect physics.
    half = size / 2
    cube('GoalMarker', (half - .7, half - .7, .0015),
         (.65, .65, .001), goal, False)

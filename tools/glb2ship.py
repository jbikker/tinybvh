# Makes the ships of testdata/instancing, for examples_new/demo_instancing_cpu.cpp and demo_instancing_gpu.cpp, from .glb files.
# usage: python tools/glb2ship.py army <verta_flat_wing.glb> <army.bin> (writes army.jpg too: the texture with the panels)
#        python tools/glb2ship.py hunter <gatchaman__phoenix.glb> <hunter.bin>
#
# The output: 3 uint32: the number of vertices, triangles and materials.
#   materials: 8 floats: colour (3), roughness, metal, glow (times the colour), 1 if the texture with the panels is on it, 0
#   vertices:  5 int16 (position (3) * 10000, uv (2) * 1000), then normal (3) * 127 as int8, and the material as uint8
#   triangles: 3 uint32
# A ship points along x, y is up, and 5 units is the length of the hunter. The demos have no light from the surroundings except
# for the Moon's, so pure metal would be black: the metal and the glass of the models are made less so.
import array, json, struct, sys

MATERIALS = { # colour, roughness, metal, glow, panels; in the order of the file
    'army': [((1, 1, 1), 0.45, 0.3, 0, 1), ((1, 0.083, 0), 1, 0, 6, 0), ((0.058,) * 3, 0.5, 0, 0, 0), ((0.004,) * 3, 0.25, 0, 0, 0),
        ((0.02,) * 3, 0.4, 0, 0, 0), ((0.8,) * 3, 0.5, 0, 0, 0)],
    'hunter': [((1, 1, 1), 0.6, 0, 0, 0), ((0.0033, 0.0262, 0.1047), 0.3, 0, 0, 0), ((0.283, 0, 0.0007), 0.3, 0, 0, 0),
        ((0.399,) * 3, 0.3, 0.3, 0, 0), ((0.004,) * 3, 0.48, 0, 0, 0), ((1, 1, 1), 0.25, 0, 0, 0), ((0.178, 0.777, 0.8), 0.5, 0, 4, 0),
        ((0.02,) * 3, 0.25, 0, 0, 0)] }
SCALE = 5 / 21.16

materials = MATERIALS[sys.argv[1]]
data = open( sys.argv[2], 'rb' ).read()
size = struct.unpack_from( '<I', data, 12 )[0]
gltf = json.loads( data[20:20 + size] )
assert len( gltf['materials'] ) == len( materials ), 'not the model that these materials are for'

def read( index, kind, count ): # an accessor, as a list of tuples
    a = gltf['accessors'][index]
    v = gltf['bufferViews'][a['bufferView']]
    first = 28 + size + v.get( 'byteOffset', 0 ) + a.get( 'byteOffset', 0 )
    step = v.get( 'byteStride', struct.calcsize( kind ) * count )
    return [struct.unpack_from( '<%d%s' % (count, kind), data, first + i * step ) for i in range( a['count'] )]

def matrix( node ): # 3 rows of 4
    if 'matrix' in node: return [[node['matrix'][c * 4 + r] for c in range( 4 )] for r in range( 3 )]
    x, y, z, w = node.get( 'rotation', [0, 0, 0, 1] )
    s, t = node.get( 'scale', [1, 1, 1] ), node.get( 'translation', [0, 0, 0] )
    R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    return [[R[r][c] * s[c] for c in range( 3 )] + [t[r]] for r in range( 3 )]

vertices, triangles = [], []
def visit( index, parent ):
    node = gltf['nodes'][index]
    m = matrix( node )
    m = [[sum( p[k] * m[k][c] for k in range( 3 ) ) + (p[3] if c == 3 else 0) for c in range( 4 )] for p in parent]
    # normals need the matrix of cofactors
    n = [[m[(r + 1) % 3][(c + 1) % 3] * m[(r + 2) % 3][(c + 2) % 3] - m[(r + 1) % 3][(c + 2) % 3] * m[(r + 2) % 3][(c + 1) % 3]
        for c in range( 3 )] for r in range( 3 )]
    for part in gltf['meshes'][node['mesh']]['primitives'] if 'mesh' in node else []:
        a, first = part['attributes'], len( vertices )
        P, N = read( a['POSITION'], 'f', 3 ), read( a['NORMAL'], 'f', 3 )
        uv = read( a['TEXCOORD_0'], 'f', 2 ) if materials[part['material']][4] else [(0, 0)] * len( P )
        for p, q, t in zip( P, N, uv ):
            q = [sum( r[k] * q[k] for k in range( 3 ) ) for r in n]
            l = sum( k * k for k in q ) ** 0.5 or 1
            vertices.append( ([sum( r[k] * p[k] for k in range( 3 ) ) + r[3] for r in m], [k / l for k in q], t, part['material']) )
        kind = { 5121: 'B', 5123: 'H', 5125: 'I' }[gltf['accessors'][part['indices']]['componentType']]
        triangles.extend( i[0] + first for i in read( part['indices'], kind, 1 ) )
    for child in node.get( 'children', [] ): visit( child, m )
for root in gltf['scenes'][gltf.get( 'scene', 0 )]['nodes']: visit( root, [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]] )

low, high = ([f( v[0][k] for v in vertices ) for k in range( 3 )] for f in (min, max))
middle = [(a + b) / 2 for a, b in zip( low, high )]
with open( sys.argv[3], 'wb' ) as f:
    f.write( struct.pack( '<3I', len( vertices ), len( triangles ) // 3, len( materials ) ) )
    for color, rough, metal, glow, panels in materials: f.write( struct.pack( '<8f', *color, rough, metal, glow, panels, 0 ) )
    for P, N, uv, material in vertices: # the models look along z
        p = [round( (P[k] - middle[k]) * SCALE * 10000 ) for k in range( 3 )]
        q = [round( k * 127 ) for k in N]
        f.write( struct.pack( '<5h3bB', p[2], p[1], -p[0], round( uv[0] * 1000 ), round( uv[1] * 1000 ), q[2], q[1], -q[0], material ) )
    f.write( array.array( 'I', triangles ).tobytes() )
if any( m[4] for m in materials ): # the first image of the file
    v = gltf['bufferViews'][gltf['images'][0]['bufferView']]
    first = 28 + size + v.get( 'byteOffset', 0 )
    open( sys.argv[3].replace( '.bin', '.jpg' ), 'wb' ).write( data[first:first + v['byteLength']] )
print( '%s: %d vertices, %d triangles; size %s' % (sys.argv[3], len( vertices ), len( triangles ) // 3,
    ' x '.join( '%.2f' % ((high[k] - low[k]) * SCALE) for k in (2, 1, 0) )) )

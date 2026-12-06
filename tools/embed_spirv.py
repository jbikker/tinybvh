# Puts a SPIR-V binary into a source file, as 32-bit words between the lines '// SPIR-V begin' and '// SPIR-V end'.
# usage: python tools/embed_spirv.py <file.spv> <source file>   (kernels/compile_vk.sh runs it for tiny_bvh_vk.h)
import struct, sys

spv, target = sys.argv[1], sys.argv[2]
data = open( spv, 'rb' ).read()
assert len( data ) % 4 == 0 and data[:4] == b'\x03\x02\x23\x07', 'not a SPIR-V binary: ' + spv
words = struct.unpack( '<%dI' % (len( data ) // 4), data )
text = open( target, 'rb' ).read().decode( 'utf-8' )
eol = '\r\n' if '\r\n' in text else '\n'
lines = text.split( eol )
begin = next( i for i, l in enumerate( lines ) if l.strip() == '// SPIR-V begin' )
end = next( i for i, l in enumerate( lines ) if l.strip() == '// SPIR-V end' )
body = [ '\t' + ', '.join( '0x%08x' % w for w in words[i:i + 8] ) + ',' for i in range( 0, len( words ), 8 ) ]
lines = lines[:begin + 1] + body + lines[end:]
open( target, 'wb' ).write( eol.join( lines ).encode( 'utf-8' ) )
print( '%s: %d words of SPIR-V from %s' % (target, len( words ), spv) )

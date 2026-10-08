"""Retain original glyph pixels while sharing fallback data for unused Unicode.

Keep the full Unicode lookup table and all original encoding/header flags so
the screen's existing font indexing remains valid. Only bitmap storage shrinks.
"""
import struct


def compact_font(font, characters):
    from usarthmi.zi_font import ZiFont
    wanted={font._map_char_to_codepoint(c) for c in characters}
    wanted.add(ord('?'))
    missing=wanted-font.glyphs.keys()
    if missing: raise ValueError('Missing requested font characters: '+str(missing))
    raw=font.raw
    base=44+font.descriptor_len
    table_end=base+font.character_count*10
    result=bytearray(raw[:table_end])
    shared={}

    def bitmap(glyph):
        # Deduplicate only identical encoded pixels; preserve rendering data.
        if glyph.data not in shared:
            if font.align8:
                result.extend(b'\0'*((-(len(result)-base))%8))
            offset=len(result)-base
            shared[glyph.data]=offset//8 if font.align8 else offset
            result.extend(glyph.data)
        return shared[glyph.data]

    fallback=font.glyphs[ord('?')]
    for pos in range(base,table_end,10):
        codepoint=int.from_bytes(raw[pos:pos+2],'little')
        glyph=font.glyphs[codepoint] if codepoint in wanted else fallback
        offset=bitmap(glyph)
        result[pos+2:pos+5]=bytes((glyph.width,glyph.kerning_left,glyph.kerning_right))
        result[pos+5:pos+8]=offset.to_bytes(3,'little')
        result[pos+8:pos+10]=len(glyph.data).to_bytes(2,'little')
    struct.pack_into('<I',result,0x14,len(result)-44)
    rebuilt=ZiFont.from_bytes(bytes(result))
    assert rebuilt.character_count==font.character_count
    assert rebuilt.character_height==font.character_height
    for codepoint in wanted:
        assert rebuilt.glyphs[codepoint]==font.glyphs[codepoint]
    return bytes(result)

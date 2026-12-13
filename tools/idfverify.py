import sys,struct,hashlib
def verify(img, part_offset=0x10000, name=''):
    d=img
    magic,nseg,mode,szfreq,entry=struct.unpack('<BBBBI',d[:8])
    ext=d[8:24]
    hash_app=ext[15]
    assert magic==0xE9,'magic'
    cur=24; ck=0xEF
    segs=[]
    for i in range(nseg):
        addr,ln=struct.unpack('<II',d[cur:cur+8]); doff=cur+8
        segs.append((i,hex(addr),ln,hex(doff), (part_offset+doff)%0x10000==addr%0x10000 if (0x3c000000<=addr<0x3e000000 or 0x42000000<=addr<0x44000000) else None))
        for j in range(0,ln,4):
            w=struct.unpack('<I',d[doff+j:doff+j+4])[0]; ck^=w
        cur=doff+ln
    calc=(ck>>24 ^ ck>>16 ^ ck>>8 ^ ck)&0xff
    # checksum position: pad so that checksum is last byte of 16-byte block
    pos=cur + (15 - (cur % 16))
    read=d[pos]
    end=pos+1
    ok_hash=None
    if hash_app:
        ok_hash = hashlib.sha256(d[:end]).digest()==d[end:end+32]
    print(name,'segs',segs); print(name,'calc %#x read %#x'%(calc,read),'hash',ok_hash,'image_len',end+(32 if hash_app else 0),'file',len(d))
d=open(sys.argv[1],'rb').read()
off=int(sys.argv[2],0) if len(sys.argv)>2 else 0
verify(d[off:],name=sys.argv[1])

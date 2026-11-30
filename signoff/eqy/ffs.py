import json,sys
d=json.load(open(sys.argv[1]))
m=d['modules']['tt_um_akln0401_nuntius']
bitname={}
for n,v in m['netnames'].items():
    for b in v['bits']:
        if isinstance(b,int): bitname.setdefault(b,[]).append(n)
ff=set()
for c,v in m['cells'].items():
    if v['type'] in('$dff','$adff','$dffe','$sdff','$adffe','$sdffe','$aldff','$aldffe'):
        ff.update(b for b in v['connections']['Q'] if isinstance(b,int))
res=[sorted(bitname.get(b,['?'])) for b in ff]
json.dump(res,open(sys.argv[2],'w'))
print(len(ff))

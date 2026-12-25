import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import fetch_tiles as f
f.jobs=lambda k:[(z,x,y) for z in(10,11) for x in range(531*2**(z-10),535*2**(z-10)) for y in range(361*2**(z-10),365*2**(z-10))]
f.main('swiss')

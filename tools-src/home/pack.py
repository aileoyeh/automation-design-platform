import sys
from PIL import Image
d,o=sys.argv[1:]; Image.open(d+'/machine.png').save(o+'/machine.webp',quality=86,method=6,alpha_quality=90)
i=Image.open(d+"/id.png"); i.resize((1500,780),0).save(o+"/id.png",optimize=True)

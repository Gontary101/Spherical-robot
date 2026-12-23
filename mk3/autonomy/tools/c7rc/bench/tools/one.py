"""a few rows of the bench: one.py part 'name' ... (env MK)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
for n in sys.argv[2:]:
    for j in B.jobs(sys.argv[1],None,0,os.environ.get('CARGO')):
        if n in j[1][1]: r=B.one(j)

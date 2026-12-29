"""hang_test.py stack|drive ID RUN N (domain 94 or 95, LOCALHOST): many goals at the place where the robot stands, with the fake world; counts goals that hang for 10 s."""
import sys,os,traceback; from types import SimpleNamespace as N
R='/home/pa28/workspaces/waffle_mpx/nav_bench'; sys.path.insert(0,R); os.chdir(R); what,i,run,n=sys.argv[1:5]; assert os.environ['ROS_DOMAIN_ID'] in('94','95') and os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
import rclpy; code=1
try:
    if what=='stack':
        import stack; rclpy.init(); stack.run(N(id=i,run=run,bag=None,duration=None,wait=120,wall_clock=False,lua=str(stack.LUA)),{'id':i,'run':run,'host':'pc','bag':None})
    else:
        import drive; drive.GOAL_LIMIT,drive.TRIES=10,3; drive.course=lambda name,start,loop:[(start[0],start[1],0.0)]*int(n)
        drive.drive(N(run=run,seed=1,course='forward',idle=0,wait=120,range_min=.12,push=False,fake=True),{'run':run,'course':'stress','seed':1,'range_min':.12,'world':'fake'})
    code=0
except Exception: traceback.print_exc()
sys.stdout.flush(); os._exit(code)

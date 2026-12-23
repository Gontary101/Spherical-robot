b=bl.MB(9); b.abox(L.X_WEST-.285,L.X_WEST-.015,-47,-3.63,0,.8895,'wall_',r=.004); b.abox(L.X_WEST-.3,L.X_WEST,-47,-3.63,.89,.95,'wall_',r=.004); b.abox(9.5,9.74,-12,-3.6,0,1.47,'wall_',r=.004); b.quad([(3,-14,.12),(9.5,-14,.12),(9.5,14,.12),(3,14,.12)],'floor_'); b.obj('w',C)
G.park(C); bpy.data.objects.remove(bpy.data.objects['park_wall']); G.climbers(C); WI.pose(s,10.)

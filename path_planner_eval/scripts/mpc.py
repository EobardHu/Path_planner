#!/usr/bin/env python3
# =============================================================================
# mpc.py — Linearised MPC Navigation Controller (ROS1 Noetic, Python 3)
# =============================================================================
# * Solves a convex MPC (cvxpy + OSQP) at 10 Hz to command v and ω on /cmd_vel
# * Uses /map (OccupancyGrid) → A* global path   (inflated by robot &0.7 m)
# * Uses /odom (Odometry) for pose; /imu (Imu) optional to refine yaw
# * Linearises dynamics around current heading θ0 so cvxpy remains convex
# * All parameters overridable via ROS params
# -----------------------------------------------------------------------------
# 2025-05-30  Jiawen Hu 
# =============================================================================
import rospy, numpy as np, cvxpy as cp
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
import tf.transformations as tft
from scipy.ndimage import binary_dilation
from scipy.interpolate import CubicSpline
from collections import deque

# -----------------------------------------------------------------------------
def q2yaw(q):
    return tft.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

def astar(start, goal, occ):
    H, W = occ.shape
    dirs  = [(-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)]
    def inside(p): return 0<=p[0]<H and 0<=p[1]<W
    g,f,par,open = {start:0},{start:np.hypot(*(np.subtract(goal,start)))},{},set([start])
    while open:
        cur=min(open,key=lambda n:f[n])
        if cur==goal:
            path=[cur]; 
            while cur in par: cur=par[cur]; path.append(cur)
            return path[::-1]
        open.remove(cur)
        for d in dirs:
            nb=(cur[0]+d[0],cur[1]+d[1])
            if not inside(nb) or occ[nb]:  continue
            tentative=g[cur]+np.hypot(*d)
            if tentative<g.get(nb,np.inf):
                par[nb]=cur; g[nb]=tentative
                f[nb]=tentative+np.hypot(*(np.subtract(goal,nb)))
                open.add(nb)
    return None
# -----------------------------------------------------------------------------
class MPC:
    def __init__(self):
        rospy.init_node("mpc_controller")

        # ---------- params ----------
        self.dt   = rospy.get_param("~dt",0.1)
        self.N    = rospy.get_param("~horizon",15)

        self.v_max    = rospy.get_param("~max_vel_x",0.8)
        self.v_back   = rospy.get_param("~max_vel_x_backwards",0.2)
        self.w_max    = rospy.get_param("~max_vel_theta",0.6)
        self.acc_v    = rospy.get_param("~acc_lim_x",0.5)
        self.acc_w    = rospy.get_param("~acc_lim_theta",1.0)
        self.radius   = rospy.get_param("~robot_radius",0.55)
        self.infl_rad = rospy.get_param("~inflation_radius",0.7)

        # goal & tolerance
        self.goal = np.array([rospy.get_param("~goal_x",12.0),
                              rospy.get_param("~goal_y",-5.0),
                              rospy.get_param("~goal_yaw",0.0)])
        self.xy_tol   = rospy.get_param("~xy_tolerance",0.1)
        self.yaw_tol  = rospy.get_param("~yaw_tolerance",0.1)

        # topics
        pose_topic = rospy.get_param("~pose_topic","/odom")
        imu_topic  = rospy.get_param("~imu_topic","/imu")

        self.Q = np.diag(rospy.get_param("~Q",[1,1,0.3]))
        self.R = np.diag(rospy.get_param("~R",[0.2,0.2]))

        # ---------- state ----------
        self.x = np.zeros(3)           # pose
        self.u_last = np.zeros(2)      # v w
        self.map_ready=False; self.map_i=None; self.occ=None
        self.path = deque()

        # ---------- ros ----------
        rospy.Subscriber(pose_topic,Odometry,self.odom_cb,queue_size=1)
        rospy.Subscriber(imu_topic ,Imu,self.imu_cb,queue_size=1)
        rospy.Subscriber("/map",OccupancyGrid,self.map_cb,queue_size=1)
        self.cmd_pub=rospy.Publisher("/cmd_vel",Twist,queue_size=1)
        self.rate = rospy.Rate(1.0/self.dt)

        # wait map
        rospy.loginfo("Waiting for /map ...")
        while not rospy.is_shutdown() and not self.map_ready:
            rospy.sleep(0.1)
        self.build_global_path()
        rospy.loginfo("Controller ready.")
        self.loop()
    # -------------------------------------------------------------------------
    def odom_cb(self,msg):
        p=msg.pose.pose.position; q=msg.pose.pose.orientation
        self.x[:]=[p.x,p.y,q2yaw(q)]
    def imu_cb(self,msg):
        self.x[2]=q2yaw(msg.orientation)
    def map_cb(self,msg):
        self.map_i=msg.info
        data=np.array(msg.data).reshape(msg.info.height,msg.info.width)
        occ=(data>50); cells=int(self.infl_rad/msg.info.resolution)
        self.occ=binary_dilation(occ,np.ones((1+2*cells,1+2*cells)))
        self.map_ready=True
    # -------------------------------------------------------------------------
    def build_global_path(self):
        res=self.map_i.resolution; ox=self.map_i.origin.position.x; oy=self.map_i.origin.position.y
        to_cell=lambda xy:(int((xy[1]-oy)/res),int((xy[0]-ox)/res))
        start=to_cell(self.x[:2]); goal=to_cell(self.goal[:2])
        idx_path=astar(start,goal,self.occ)
        if idx_path is None:
            rospy.logwarn("A* failed, using straight line.")
            self.path=deque([(self.x[0]+i*(self.goal[0]-self.x[0]),
                              self.x[1]+i*(self.goal[1]-self.x[1]),
                              self.goal[2])
                             for i in np.linspace(0,1,100)])
            return
        raw=np.array([[c*res+ox+res/2., r*res+oy+res/2.]
                      for r,c in idx_path])
        s=np.hstack(([0],np.cumsum(np.linalg.norm(np.diff(raw,axis=0),axis=1))))
        csx=CubicSpline(s,raw[:,0]); csy=CubicSpline(s,raw[:,1])
        seg=np.linspace(0,s[-1],5*len(raw))
        self.path.clear()
        for s_i in seg:
            x,y = csx(s_i),csy(s_i)
            if not self.path or np.hypot(x-self.path[-1][0],y-self.path[-1][1])>0.05:
                dx=csx(s_i+1e-3)-csx(max(s_i-1e-3,0))
                dy=csy(s_i+1e-3)-csy(max(s_i-1e-3,0))
                yaw=np.arctan2(dy,dx)
                self.path.append((x,y,yaw))
    # -------------------------------------------------------------------------
    def ref_segment(self):
        if not self.path: return np.tile(self.x,(self.N,1))
        d=[np.hypot(px-self.x[0],py-self.x[1]) for px,py,_ in self.path]
        i=min(range(len(d)),key=d.__getitem__)
        return np.array([self.path[min(i+k,len(self.path)-1)] for k in range(self.N)])
    # -------------------------------------------------------------------------
    def solve_mpc(self,x0,ref):
        x=cp.Variable((3,self.N+1)); u=cp.Variable((2,self.N))
        cost=0; cons=[x[:,0]==x0]
        c0, s0 = np.cos(x0[2]), np.sin(x0[2])

        vmin=-self.v_back
        for k in range(self.N):
            next_state = x[:,k] + self.dt*cp.hstack([ u[0,k]*c0,
                                                      u[0,k]*s0,
                                                      u[1,k]])
            cons += [x[:,k+1]==next_state]
            cost += cp.quad_form(x[:,k]-ref[k], self.Q) + cp.quad_form(u[:,k],self.R)
            cons += [u[0,k]<=self.v_max, u[0,k]>=vmin,
                     cp.abs(u[1,k])<=self.w_max]

            dv = u[0,k]- (self.u_last[0] if k==0 else u[0,k-1])
            dw = u[1,k]- (self.u_last[1] if k==0 else u[1,k-1])
            cons += [cp.abs(dv)<=self.acc_v*self.dt,
                     cp.abs(dw)<=self.acc_w*self.dt]
        prob=cp.Problem(cp.Minimize(cost),cons)
        prob.solve(solver=cp.OSQP,warm_start=True,verbose=False)
        if prob.status!=cp.OPTIMAL:
            rospy.logwarn_throttle(2,"MPC not optimal: %s",prob.status)
            return np.zeros(2), np.inf
        return u.value[:,0], cost.value
    # -------------------------------------------------------------------------
    def at_goal(self):
        pos=np.hypot(self.x[0]-self.goal[0], self.x[1]-self.goal[1])
        yaw=np.abs(np.arctan2(np.sin(self.x[2]-self.goal[2]),
                              np.cos(self.x[2]-self.goal[2])))
        return pos<self.xy_tol and yaw<self.yaw_tol
    # -------------------------------------------------------------------------
    def loop(self):
        while not rospy.is_shutdown():
            start_time = rospy.get_time()

            if self.at_goal():
                rospy.loginfo("[Status] Reached goal.")
                self.cmd_pub.publish(Twist())
                self.rate.sleep()
                continue

            ref = self.ref_segment()
            u, cost_val = self.solve_mpc(self.x.copy(), ref)

            cmd = Twist()
            cmd.linear.x = float(u[0])
            cmd.angular.z = float(u[1])
            self.u_last = u
            self.cmd_pub.publish(cmd)

            duration = rospy.get_time() - start_time
            rospy.loginfo_throttle(1, "[Timing] Cycle time: %.4fs" % duration)
            rospy.loginfo_throttle(1, "[Control] v=%.2f, w=%.2f" % (cmd.linear.x, cmd.angular.z))
            rospy.loginfo_throttle(1, "[Optimization] Cost value: %.2f" % cost_val)
            rospy.loginfo_throttle(1, "[Path] Reference segment length: %d" % len(ref))

            self.rate.sleep()
# -----------------------------------------------------------------------------
if __name__=="__main__":
    try: MPC()
    except rospy.ROSInterruptException: pass
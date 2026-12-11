import sys
import numpy as np
from matplotlib import pyplot as plt

class Point:
    #存储代价信息并且可溯源的点
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.parent = None
        self.cost = sys.maxsize
        self.basecost=sys.maxsize

    def __eq__(self, __o):
        return self.x==__o.x and self.y==__o.y

    def dist(self, ptb):
        #计算到另一点的距离和角度欧氏距离
        dx=ptb.x-self.x 
        dy=ptb.y-self.y
        c=dx**2+dy**2
        rad=np.arctan2(dy,dx)  #-pi,pi
        return c**0.5, rad

class AStar:
    def __init__(self, mp):
        self.map=mp  #A 2D numpy array represent the map
        self.size=mp.shape
        self.path =[]
        self.open_set = []
        self.close_set = []

    def IsObstacle(self,x,y): 
        #判断位置x,y是否是障碍物
        return self.map[y,x]>0
       
    def BaseCost(self,s, p):
        if s==p:
            return 0
        x_dis = p.x-p.parent.x
        y_dis = p.y-p.parent.y
        return (x_dis**2+y_dis**2)**0.5+p.parent.basecost  

    def HeuristicCost(self, p,g):
        #计算启发代价h(n),为点p到点g间的欧氏距离
        x_dis = g.x-p.x
        y_dis = g.y-p.y
        return (x_dis**2+y_dis**2)**0.5

    def TotalCost(self, s,p,g):
        #计算从点s到点g，经过点p的估计总代价
        bc=self.BaseCost(s,p)
        p.basecost=bc
        return  bc+ self.HeuristicCost(p,g)

    def IsValidPoint(self, x, y):
        #判断位置x,y是否可达
        if x < 0 or y < 0:
            return False
        if x >= self.size[1] or y >= self.size[0]:
            return False
        return not self.IsObstacle(x, y)

    def IsInPointList(self, p, point_list):
        #得到点p在列表中的索引值
        for idx,point in enumerate(point_list):
            if point==p:
                return idx  
        return -1

    def IsInOpenList(self, p):
        return self.IsInPointList(p, self.open_set)

    def IsInCloseList(self, p):
        return self.IsInPointList(p, self.close_set)

    def ProcessPoint(self, x, y, parent):
        if not self.IsValidPoint(x, y):
            return 
        curp = Point(x, y)
        if self.IsInCloseList(curp)>-1:
            return 
        index=self.IsInOpenList(curp)
        if index>-1:
            p=self.open_set[index]
            if p.cost>(parent.basecost+p.dist(parent)[0]+self.HeuristicCost(p,self.g)):
                p.parent = parent
                p.cost = self.TotalCost(self.s,p,self.g)
                self.open_set[index]=p
        else:
            curp.parent = parent
            curp.cost = self.TotalCost(self.s,curp,self.g)
            self.open_set.append(curp)

    def SelectPointInOpenList(self):
        #选择代价最低的点
        selected_index = -1
        min_cost = sys.maxsize
        for index,p in enumerate(self.open_set):
            if p.cost==sys.maxsize:
                cost = self.TotalCost(self.s,p,self.g)
                p.cost=cost
            else:
                cost=p.cost
            if cost < min_cost:
                min_cost = cost
                selected_index = index
        return selected_index

    def BuildPath(self, p):
        #该获取到p的路径，方法是私有方法由Run方法调用
        path = []
        while p is not None:    #确保p不为None，p为None时表示结束
            path.insert(0, p)   #从终点倒序插入     
            p = p.parent  # 移动到父节点
        self.path = path
        return path
    
    def Run(self,s,g):
        #s是起始点，g是终点
        self.s=s 
        self.g=g
        s.cost = 0
        s.basecost=0
        #将起始点加入open_set
        self.open_set.append(s)
        while True:
            index = self.SelectPointInOpenList()
            if index < 0:
                print('No path found, algorithm failed!!!')
                return
            p = self.open_set[index]

            if p==g:#self.IsEndPoint(p, g):
                return self.BuildPath(p)

            del self.open_set[index]
            self.close_set.append(p)

            # 处理８邻域
            x = p.x
            y = p.y
            self.ProcessPoint(x-1,y, p)
            self.ProcessPoint(x+1,y, p)
            self.ProcessPoint(x,y-1, p)
            self.ProcessPoint(x,y+1, p)
            self.ProcessPoint(x -1, y-1, p)
            self.ProcessPoint(x +1, y-1, p)
            self.ProcessPoint(x -1, y+1, p)
            self.ProcessPoint(x +1, y+1, p)

    def show(self):
        #显示路径
        if self.path:
            z=np.copy(self.map)
            for p in self.path:
                z[p.y,p.x]=150
            plt.imshow(z)
            plt.show()

    def update(self,newst):
        #当机器人移动后的新位置根据已有路径重新规划进行路径的调整
        idx=None
        maxstep=15
        if len(self.path)>maxstep:
            midp=self.path[maxstep]
            idx=maxstep
        elif len(self.path)>0:
            midp=self.path[-1]
            idx=-1
        else:
            return self.path
        p1=Point(newst.x,newst.y)
        path=AStar(self.map).Run(p1,midp)
        print(len(path),len(self.path),newst.x,newst.y,midp.x,midp.y)
        if idx>=maxstep:
            self.path=path+self.path[maxstep+1:]
        else:
            self.path=path
        return self.path

    def getspeed(self):
        #通过此获得机器人局部目标和距离，当前坐标20个单位
        if len(self.path)>20:
            pt=self.path[20]
        else:
            pt=self.path[-1]
        st=self.path[0]
        return st.dist(pt)
    

def main():
    print('Astar')
    
if __name__=='__main__':
    #mp=np.load('map_data.npy')#(np.random.random((120,100))>0.90)*100
    mp = (np.random.random((120,160))>0.95)*100
    stx,sty=10,10 
    edx,edy=150,110
    mp[sty,stx]=0
    mp[edy,edx]=0
    astar = AStar(mp)
    points=astar.Run(s = Point(stx,sty),g = Point(edx,edy))
    print(len(points))
    print(astar.getspeed())
    astar.show()
    while len(astar.path)>20:
        cp=astar.path[5]
        astar.update(cp)
        print(astar.getspeed())
        astar.show()


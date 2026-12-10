import numpy as np
import transforms3d as t3d


class Pos3D:
    def __init__(self, *xyz):
        if len(xyz) == 3:
            self._x, self._y, self._z = xyz[0], xyz[1], xyz[2] 
        elif len(xyz) == 1 and isinstance(xyz[0], Pos3D):
            self._x, self._y, self._z = xyz[0]._x, xyz[0]._y, xyz[0]._z
        elif len(xyz) == 1 and isinstance(xyz[0], np.ndarray):
            self._x, self._y, self._z = xyz[0]
        else:
            raise ValueError("Invalid arguments")
    def __add__(self, other):
        return Pos3D(self._x + other._x, self._y + other._y, self._z + other._z)
    def __sub__(self, other):
        return Pos3D(self._x - other._x, self._y - other._y, self._z - other._z)
    def __mul__(self, scale):
        return Pos3D(self._x * scale, self._y * scale, self._z * scale)
    def getArray(self):
        return np.array([self._x, self._y, self._z])
    def norm(self):
        norm_value = np.sqrt(self._x * self._x + self._y * self._y + self._z * self._z)
        return norm_value
    def getEuclideanDistance(self, other):
        return np.sqrt((self._x - other._x) ** 2 + (self._y - other._y) ** 2 + (self._z - other._z) ** 2)
    def __str__(self):
        return "pos3d:({0},{1},{2})".format(self._x,self._y,self._z)

class Orient3D:
    def __init__(self, *args):
        if len(args) == 3:
            #yaw_deg,pitch_deg,roll_deg
            self._yawDeg,self._pitchDeg,self._rollDeg = args[0],args[1],args[2]
            self._quaternion = t3d.euler.euler2quat(self._rollDeg*3.1415926/180, self._pitchDeg*3.1415926/180, self._yawDeg*3.1415926/180, 'sxyz')
            self._rotationMatrix = t3d.euler.euler2mat(self._rollDeg*3.1415926/180, self._pitchDeg*3.1415926/180, self._yawDeg*3.1415926/180, 'sxyz')
        elif len(args) == 4:
            #w,x,y,z
            self._quaternion = np.array([args[0], args[1], args[2], args[3]])
            self._rollDeg, self._pitchDeg, self._yawDeg = t3d.euler.quat2euler(self._quaternion, 'sxyz')
            self._rollDeg = self._rollDeg *180/3.1415926
            self._pitchDeg = self._pitchDeg *180/3.1415926
            self._yawDeg = self._yawDeg *180/3.1415926
            self._rotationMatrix = t3d.quaternions.quat2mat(self._quaternion)
        elif len(args) == 1 and isinstance(args[0], Orient3D):
            #Orient3D
            self._quaternion = args[0]._quaternion
            self._rollDeg, self._pitchDeg, self._yawDeg = args[0]._rollDeg, args[0]._pitchDeg, args[0]._yawDeg
            self._rotationMatrix = args[0]._rotationMatrix
        elif len(args) == 1 and isinstance(args[0], np.ndarray) and args[0].ndim == 1 and args[0].shape[0] == 3:
            #np.array([yaw_deg, pitch_deg, roll_deg])
            self._yawDeg,self._pitchDeg,self._rollDeg = args[0][0], args[0][1], args[0][2]
            self._quaternion = t3d.euler.euler2quat(self._rollDeg*3.1415926/180, self._pitchDeg*3.1415926/180, self._yawDeg*3.1415926/180, 'sxyz')
            self._rotationMatrix = t3d.euler.euler2mat(self._rollDeg*3.1415926/180, self._pitchDeg*3.1415926/180, self._yawDeg*3.1415926/180, 'sxyz')
        elif len(args) == 1 and isinstance(args[0], np.ndarray) and args[0].ndim == 1 and len(args[0]) == 4:
            #np.array([w,x,y,z])
            self._quaternion = args[0]
            self._rollDeg, self._pitchDeg, self._yawDeg = t3d.euler.quat2euler(self._quaternion, 'sxyz')
            self._rollDeg = self._rollDeg *180/3.1415926
            self._pitchDeg = self._pitchDeg *180/3.1415926
            self._yawDeg = self._yawDeg *180/3.1415926
            self._rotationMatrix = t3d.quaternions.quat2mat(self._quaternion)
        elif len(args) == 1 and  isinstance(args[0], np.ndarray) and args[0].shape[0] == 3 and args[0].shape[1] == 3:
            #Rotation Matrix
            self._rotationMatrix = args[0]
            self._quaternion = t3d.quaternions.mat2quat(self._rotationMatrix)
            self._rollDeg, self._pitchDeg, self._yawDeg = t3d.euler.mat2euler(self._rotationMatrix, 'sxyz')
            self._rollDeg = self._rollDeg *180/3.1415926
            self._pitchDeg = self._pitchDeg *180/3.1415926
            self._yawDeg = self._yawDeg *180/3.1415926
        else:
            raise ValueError("Orient3D.__init__: invalid arguments")
    @classmethod
    def createByAxAngle(cls, *axangle):
        #ax,ay,az
        ax,ay,az,rad = 0,1,0,0
        if len(axangle) == 1:
            ax, ay, az = axangle[0]
        elif len(axangle) == 3:
            ax,ay,az = axangle[0],axangle[1],axangle[2]
        else:
            raise ValueError("Orient3D.createByAxAngle: invalid arguments")
        rad = np.sqrt(ax**2+ay**2+az**2)
        ax,ay,az = ax/rad,ay/rad,az/rad
        rotationMatrix = (t3d.axangles.axangle2mat([ax,ay,az], rad))
        return cls(rotationMatrix)
    def __mul__(self, other):
        if isinstance(other, Orient3D):
            return Orient3D(self._rotationMatrix.dot(other._rotationMatrix))
        elif isinstance(other, Pos3D):
            return Pos3D(self._rotationMatrix.dot(other.getArray()))
    def __truediv__(self, other):
        return Orient3D(np.dot(other._rotationMatrix.T, self._rotationMatrix))
    def getEulerDeg(self):
        return np.array([self._yawDeg, self._pitchDeg, self._rollDeg])
    def getInvOrient(self):
        return Orient3D(self._rotationMatrix.T)
    def __str__(self):
        return "orient3d:\n   euler_deg({0},{1},{2})\n   quat({3},{4},{5},{6})\n   rot({7},{8},{9}\n       {10},{11},{12}\n       {13},{14},{15})  \
            ".format(self._yawDeg, self._pitchDeg, self._rollDeg, \
                    self._quaternion[0], self._quaternion[1], self._quaternion[2], self._quaternion[3], \
                    self._rotationMatrix[0][0], self._rotationMatrix[0][1], self._rotationMatrix[0][2], \
                    self._rotationMatrix[1][0], self._rotationMatrix[1][1], self._rotationMatrix[1][2], \
                    self._rotationMatrix[2][0], self._rotationMatrix[2][1], self._rotationMatrix[2][2])

class Pose3D:
    def __init__(self, *args):
        if len(args) == 1 and isinstance(args[0], Pose3D):
            self._pos, self._orient = args[0]._pos, args[0]._orient
        elif len(args) == 2 and isinstance(args[0], (Pos3D, np.ndarray)) and isinstance(args[1], (Orient3D, np.ndarray)):
            self._pos = Pos3D(args[0])
            self._orient = Orient3D(args[1])
        elif len(args) == 6:
            self._pos = Pos3D(args[0], args[1], args[2])
            self._orient = Orient3D(args[3], args[4], args[5])
        elif len(args) == 7:
            self._pos = Pos3D(args[0], args[1], args[2])
            self._orient = Orient3D(args[3], args[4], args[5], args[6])
        else:
            raise ValueError("Pose3D.__init__: invalid arguments")
    def __mul__(self, other):
        if isinstance(other, Pose3D):
            return Pose3D(self._pos+self._orient*other._pos, self._orient*other._orient)
        elif isinstance(other, Pos3D):
            return Pos3D(self._pos+self._orient*other)
        else:
            raise ValueError("Pose3D *: invalid arguments")
    def __truediv__(self, other):
        inv_orient_other = other._orient.getInvOrient()
        delta_pos = inv_orient_other*(self._pos - other._pos)
        delta_orient = inv_orient_other * self._orient
        return Pose3D(delta_pos, delta_orient)
    def getEuclideanDistance(self, other):
        return self._pos.getEuclideanDistance(other._pos)
    def getInvPose(self):
        inv_orient = self._orient.getInvOrient()
        inv_pos = (inv_orient*self._pos)*-1
        return Pose3D(inv_pos, inv_orient)
    def __str__(self):
        return '[pose3d]\n ' + str(self._pos) +"\n "+ str(self._orient)


if __name__ == '__main__':
    print("test Orient3D:\n")
    rr = Orient3D.createByAxAngle(0.0880046633785173,-0.1438297669950736,-0.01681725978866708)
    print(rr)
    print(Orient3D.createByAxAngle(-0.04072613895794414,0.2594575313199333,-0.0512323346342162))

    print("\n\ntest pose3d:\n")
    p1 = Pos3D(0.4235, 0.0048, 1.14328)
    r1 = Orient3D(-90.2035, 0.456841, -126.271)
    pose1 = Pose3D(p1, r1)
    pose2 = Pose3D(0.5, 0.25,0.16, -10, 40, -30)
    pose3 = pose1 * pose2
    print(pose3/pose1)
    print(pose1.getInvPose())
    print(pose2.getInvPose())
    print(pose1.getEuclideanDistance(pose2))

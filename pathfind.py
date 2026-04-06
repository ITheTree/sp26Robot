import math

def lawOfCosines(angleDiff,dist1,dist2):
    angleDiff = math.radians(angleDiff)
    tempVar = (dist1 * dist2) * 2
    return math.sqrt( ((dist1 + dist2) ** 2) - tempVar * math.cos(angleDiff) - tempVar) 

def lawOfSines(angleDiff,dist2,dist3):
    angleDiff = math.radians(angleDiff)
    return math.arcsin((dist2 * math.sin(angleDiff))/dist3)

def candidates(points,minDist):
    candidates = []
    for i in range(len(points) - 1):
        pointA = (points[i][0],points[i][1])
        pointB = (points[i+1][0],points[i+1][1])
        
        dist = lawOfCosines(pointB[1]-pointA[1],pointA[0],pointB[0])
        if dist > minDist:
            candidates.append((pointA))
    return candidates

def centerOfPoints(a,b):
    avgDist = (a[0] + b[0]) / 2
    centerAngle = a[1] + ((b[1] - a[1]) / 2)
    return [avgDist,centerAngle]

def validPath(points,candidate,minDist):
    side = ''
    currPoint = candidate

    if currPoint[1] > 180:
        side = 'left'
        currPoint = points[gapIndex + 1]
    else:
        side = 'right'
        currPoint = points[gapIndex - 1]

    pathPoints = []
    # TODO: Have path points include only final goal and smallest gap in the path
    smallestGap = candidate[2]
    if side == 'left':
        currPoint = points[gapIndex - (idx + 1)]
        idx = 0
        while currPoint[1] > 180:
            currPoint = points[gapIndex - (idx + 1)]
            if currPoint[0] < minDist:
                return False
            center = centerOfPoints(widestGap,currPoint)
            pathPoints.append(center)
    if side == 'right':
        currPoint = points[gapIndex + (idx + 1)]
        idx = 0
        while currPoint[1] <= 180:
            currPoint = points[gapIndex + (idx + 1)]
            if currPoint[0] < minDist:
                return False
            center = centerOfPoints(widestGap,currPoint)
            pathPoints.append(center)
    return pathPoints.reverse()

def pathfind(points,candidates):
    for cand in candidates:
        currPath = validPath(points,cand,minDist)
        if currPath != False:
            return currPath

    return False

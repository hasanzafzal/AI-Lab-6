class EightPuzzleAgent:

    def __init__(self, start, goal):
        self.start = start
        self.goal = goal

    def h(self, state):
        distance = 0
        for i in range(3):
            for j in range(3):
                val = state[i][j]
                if val != 0:
                    for x in range(3):
                        for y in range(3):
                            if self.goal[x][y] == val:
                                distance += abs(x - i) + abs(y - j)
        return distance

    def find_blank(self, state):
        for i in range(3):
            for j in range(3):
                if state[i][j] == 0:
                    return i, j
        return None, None

    def get_successors(self, state):
        successors = []
        x, y = self.find_blank(state)
        
        if x is None or y is None:
            return successors

        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]  
        for dx, dy in moves:
            nx, ny = x + dx, y + dy

            if 0 <= nx < 3 and 0 <= ny < 3:
                new_state = [row[:] for row in state]
                new_state[x][y], new_state[nx][ny] = new_state[nx][ny], new_state[x][y]
                successors.append(new_state)

        return successors

    def to_tuple(self, state):
        return tuple(tuple(row) for row in state)

    # A* Algorithm 
    def solve(self):
        open_set = [self.start]  
        
        came_from = {}
        g_score = {self.to_tuple(self.start): 0}
        f_score = {self.to_tuple(self.start): self.h(self.start)}
        
        visited = set()
        expanded = 0
        
        while open_set:
      
            current = min(open_set, key=lambda s: f_score[self.to_tuple(s)])
            open_set.remove(current)
            expanded += 1
            
            if current == self.goal:
                return self.reconstruct_path(came_from, current), expanded
            
            visited.add(self.to_tuple(current))
            
            for neighbor in self.get_successors(current):
                neighbor_t = self.to_tuple(neighbor)
                
                tentative_g = g_score[self.to_tuple(current)] + 1
                
                if neighbor_t in visited:
                    continue
                
                if neighbor_t not in g_score or tentative_g < g_score[neighbor_t]:
                    came_from[neighbor_t] = current
                    g_score[neighbor_t] = tentative_g
                    f_score[neighbor_t] = tentative_g + self.h(neighbor)
                    
                    if neighbor_t not in [self.to_tuple(s) for s in open_set]:
                        open_set.append(neighbor)
        
        return None, expanded


    def reconstruct_path(self, came_from, current):
        path = [current]
        while self.to_tuple(current) in came_from:
            current = came_from[self.to_tuple(current)]
            path.append(current)
        path.reverse()
        return path


# ---------------- RUN AGENT ----------------

start_state = [
    [1, 2, 3],
    [0, 4, 6],
    [7, 5, 8]
]

goal_state = [
    [1, 2, 3],
    [4, 5, 6],
    [7, 8, 0]
]

agent = EightPuzzleAgent(start_state, goal_state)

solution, expanded = agent.solve()


if solution:
    print("\nSolution Path:\n")
    for step in solution:
        for row in step:
            print(row)
        print("------")

    print("Total Moves (Cost):", len(solution) - 1)
    print("Expanded Nodes:", expanded)

else:
    print("No solution found")
width = 100
height = 100

with open("empty.pgm", "w") as f:
    f.write("P2\n")
    f.write(f"{width} {height}\n")
    f.write("255\n")

    for _ in range(height):
        f.write(("254 " * width) + "\n")

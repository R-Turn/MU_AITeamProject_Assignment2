
#=======importts========

import threading
import tkinter as tk 
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

#=======Class=========
class CubeControlGUI(Node):
    def __init__(self):
        super().__init__('cube_control_gui')
        self.seq_pub = self.create_publisher(String, '/stack_sequence', 10) #created 2 publisher to check the response 
        self.cmd_pub = self.create_publisher(String, '/robot_command', 10)
        self.stack_order, self.btns = [], {}

        self.root = tk.Tk()
        self.root.title('RX200 Controller')
        self.root.geometry('420x420')
        self.root.resizable(False, False)

        # Sneaky little UFO
        self.canvas = tk.Canvas(self.root, width=360, height=50, highlightthickness=0)
        self.canvas.pack(pady=5)
        self.ufo_x, self.ufo_dx, self.step = 40, 3, 0
        self.ufo = [
            self.canvas.create_arc(28, 10, 52, 30, start=0, extent=180, fill='#38BDF8'),
            self.canvas.create_oval(15, 20, 65, 34, fill="#320CC9"),
        ]

        self.light = self.canvas.create_oval(36, 25, 44, 29, fill="#06632D", outline='')
        self.animate_ufo()

        # ===Color Buttons for Order===
        tk.Label(self.root, text='1. Stacking Order (Bottom → Top)', 
                 font=('Arial', 11, 'bold'), 
                 fg='Purple').pack(pady=6)
        c_frame = tk.Frame(self.root, bg='#0F1010')
        c_frame.pack()
        for idx, (col, hex_c) in enumerate([
            ('Blue', '#2563EB'), 
            ('Red', '#DA2121'), 
            ('Yellow', '#E6EA06')]):

            b = tk.Button(c_frame, text=f'+ {col.title()}', 
                 bg=hex_c, 
                 fg='black', 
                font=('Arial', 10, 'bold'),
                width=9, 
                height=2, 
                command=lambda c=col: self.add_cube(c))
            b.grid(row=0, column=idx, padx=4)
            self.btns[col] = b

        # ===Queue and Clear out the Queue===
        self.order_var = tk.StringVar(value='Order: (Empty)')
        tk.Label(self.root, textvariable=self.order_var, 
                 font=('Arial', 10, 'bold'), 
                 wraplength=340).pack(pady=10)

        tk.Button(self.root, text='Clear Order', 
                  bg="#0F0F10", 
                  fg='#19B80D', 
                  font=('Arial', 9, 'bold'),
                  width=14, 
                  command=self.clear_order).pack()

        # =====Start / Stop Button======
        tk.Label(self.root, text='2. Execution Control', 
                 font=('Arial', 11, 'bold'), 
                 fg='Purple').pack(pady=(14, 6))
        s_frame = tk.Frame(self.root)
        s_frame.pack()
        tk.Button(s_frame, text='START', 
                  bg='#059669', fg='white', 
                  font=('Arial', 11, 'bold'),
                  width=11, 
                  height=2, 
                  command=self.start_robot).grid(row=0, column=0, padx=6)
        tk.Button(s_frame, text='STOP', 
                  bg='#B91C1C', 
                  fg='white', 
                  font=('Arial', 11, 'bold'),
                  width=11, 
                  height=2, 
                  command=self.stop_robot).grid(row=0, column=1, padx=6)

        self.status_var = tk.StringVar(value='Status: Idle')
        tk.Label(self.root, textvariable=self.status_var, font=('Arial', 10, 'bold'), fg="#010101").pack(pady=12)

    #======UFO Animation=======
    def animate_ufo(self):
        if not (30 < self.ufo_x < 330): self.ufo_dx = -self.ufo_dx
        self.step += 1
        dy = 1 if (self.step // 6) % 2 == 0 else -1
        self.ufo_x += self.ufo_dx
        for part in (*self.ufo, self.light): self.canvas.move(part, self.ufo_dx, dy)
        self.root.after(40, self.animate_ufo)

    #======show cube stack order======
    def add_cube(self, color):
        self.stack_order.append(color)
        self.btns[color].config(state='disabled')
        self.order_var.set('Order: ' + ' --> '.join(c.upper() for c in self.stack_order))
        self.status_var.set(f'Status: Added {color.upper()} ({len(self.stack_order)}/3)')

    #======show whether stack order is empty or not=======
    def clear_order(self):
        self.stack_order.clear()
        for b in self.btns.values(): b.config(state='normal')
        self.order_var.set('Order: (Empty)')
        self.status_var.set('Status: Cleared')
        self.canvas.itemconfig(self.light, fill='#FACC15')

    #======Start Button / Tell the user to pick at least one cube========
    def start_robot(self):
        if not self.stack_order:
            self.status_var.set('Status: Pick at least one cube!')
            return
        self.seq_pub.publish(String(data=','.join(self.stack_order)))
        self.cmd_pub.publish(String(data='start'))
        self.canvas.itemconfig(self.light, fill='#22C55E')
        self.status_var.set('Status: RUNNING...')#

    #=======Stop Button========
    def stop_robot(self):
        self.cmd_pub.publish(String(data='stop'))
        self.canvas.itemconfig(self.light, fill='#EF4444')
        self.status_var.set('Status: STOPPED')

    def run(self):
        threading.Thread(target=rclpy.spin, args=(self,), daemon=True).start()
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = CubeControlGUI()
    try: 
        node.run()
    finally: 
        node.destroy_node(); 
        rclpy.shutdown()


if __name__ == '__main__':
    main()
import matplotlib.pyplot as plt

# データの準備
x = [1, 2, 3, 4, 5]
y = [2, 3, 5, 7, 11]

# グラフ描画
plt.plot(x, y, marker='o')

# タイトルとラベルの設定
plt.title('Simple Line Plot')
plt.xlabel('X Axis')
plt.ylabel('Y Axis')

# グラフを表示
plt.show()
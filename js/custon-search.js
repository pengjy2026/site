// 覆盖Material的搜索逻辑，支持任意子串匹配
document.addEventListener('DOMContentLoaded', () => {
  // 等待搜索组件加载
  setTimeout(() => {
    const searchInput = document.querySelector('input[type="search"]');
    if (searchInput) {
      // 监听搜索输入
      searchInput.addEventListener('input', (e) => {
        const keyword = e.target.value.trim().toLowerCase();
        if (keyword.length < 1) return;
        // 遍历所有搜索结果，显示包含关键词的项
        document.querySelectorAll('.md-search-result__item').forEach(item => {
          const text = item.textContent.toLowerCase();
          item.style.display = text.includes(keyword) ? 'block' : 'none';
        });
      });
    }
  }, 1000);
});
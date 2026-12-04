Phan tich video van coc (lan_1..lan_3, video goc khong dua len GitHub).
1) theo_doi.py <ten_video> <khung_LED> [ty tx b1 b2]: tu khung LED-700 den LED+300, moi khung luu
   profile do sang trung binh cua dai ngang hang b1..b2 (mac dinh 420..500) va vi tri ngon (template
   hai oc tren ngon, goc trai tren tai ty,tx; subpixel) -> f21_<ten>.npz
   lan_1 9464 ; lan_2 8463 640 190 400 450 ; lan_3 4464
2) mep_coc.py: tim mep trai/phai coc (vung toi lien tuc lon nhat duoi nguong T, noi suy subpixel),
   tam coc = trung binh hai mep, tru vi tri ngon, loc trung binh 9 khung; in do dich so voi duong nen.
   Nguong: lan_1 80, lan_2 105, lan_3 100. Khung bat dau truot = dau doan lien tuc cuoi cung
   vuot duong nen + 3 px truoc khung LED (duong nen: lan_1 -450..-400, lan_2 -500..-420, lan_3 -400..-250).
Khung LED bat: tim khung dau tien kenh G-R trong vung den vuot nua bien do (den sang ~276 khung).
